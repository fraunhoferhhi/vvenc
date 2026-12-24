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
/** \file     EncCuCaches.h
    \brief    Caches and per-CU-level state that steer the mode decisions of EncCu
*/

#pragma once

#include "CommonLib/CommonDef.h"
#include "CommonLib/CodingStructure.h"
#include "CommonLib/UnitPartitioner.h"

#include <memory>
#include <vector>

//! \ingroup EncoderLib
//! \{

namespace vvenc {

static inline void getAreaIdxNew(const Area& area, const PreCalcValues &pcv, unsigned& idx1, unsigned& idx2, unsigned& idx3, unsigned& idx4)
{
  idx1 = Log2( area.width  )-2;
  idx2 = Log2( area.height )-2;
  idx3 = (area.x & pcv.maxCUSizeMask) >> MIN_CU_LOG2;
  idx4 = (area.y & pcv.maxCUSizeMask) >> MIN_CU_LOG2;
}

//////////////////////////////////////////////////////////////////////////
// CacheBlkInfoCtrl - what the encoder found for every CU size and position of the current CTU: the best modes, motion
//                    vectors and SBT decisions; read by later tests of the same area (also from other split paths)
//////////////////////////////////////////////////////////////////////////

static const int MAX_STORED_CU_INFO_REFS = 4;

struct CodedCUInfo
{
  bool      relatedCuIsValid;
  bool      isInter;
  bool      isIntra;
  bool      isSkip;
  bool      isMMVDSkip;
  bool      isIBC;
  uint8_t   BcwIdx;
  uint8_t   numPuInfoStored;
  int       poc, ctuRsAddr;
  bool      validMv[NUM_REF_PIC_LIST_01][MAX_STORED_CU_INFO_REFS];
  Mv        saveMv [NUM_REF_PIC_LIST_01][MAX_STORED_CU_INFO_REFS];
  uint32_t  puSse  [SBT_NUM_SL];
  uint8_t   puSbt  [SBT_NUM_SL];
  double    bestCost;

  bool getMv  ( const RefPicList refPicList, const int iRefIdx,       Mv& rMv ) const;
  void setMv  ( const RefPicList refPicList, const int iRefIdx, const Mv& rMv );
};

class CacheBlkInfoCtrl
{
private:
  // x in CTU, y in CTU, width, height
  CodedCUInfo*         m_codedCUInfo[6][6][MAX_CU_SIZE >> MIN_CU_LOG2][MAX_CU_SIZE >> MIN_CU_LOG2];
  CodedCUInfo*         m_codedCUInfoBuf;
  const PreCalcValues* m_pcv;

public:
  CacheBlkInfoCtrl() : m_codedCUInfoBuf( nullptr ) {}
  ~CacheBlkInfoCtrl () { destroy(); }
  CacheBlkInfoCtrl( const CacheBlkInfoCtrl& )            = delete;
  CacheBlkInfoCtrl& operator=( const CacheBlkInfoCtrl& ) = delete;

  void create   ( int ctuSize );
  void destroy  ();
  void init     ( const Slice &slice );

  CodedCUInfo& getBlkInfo   ( const UnitArea& area );
  // resets the info of the area where it is from another CTU or picture
  CodedCUInfo& initBlk      ( const UnitArea& area, int poc );

  uint8_t      findBestSbt  ( const UnitArea& area, const uint32_t curPuSse );
  bool         saveBestSbt  ( const UnitArea& area, const uint32_t curPuSse, const uint8_t curPuSbt );
};

struct BestEncodingInfo
{ 
  CodingUnit      cu;
  TransformUnit   tu;
  int             poc;
  Distortion      dist;
  double          costEDO;
};

// Hands out runs of T from chunks that are kept for reuse. Runs never move, so pointers into them
// stay valid until reset() makes all chunks available again.
template<typename T, size_t ChunkSize>
class ReusableChunkArena
{
public:
  T* take( const size_t n )
  {
    CHECK( n > ChunkSize, "Run larger than an arena chunk" );
    if( m_current < 0 || m_used + n > ChunkSize )
    {
      m_current++;
      if( m_current == ( int ) m_chunks.size() )
      {
        m_chunks.emplace_back( new T[ChunkSize] );
      }
      m_used = 0;
    }
    T* run  = m_chunks[m_current].get() + m_used;
    m_used += n;
    return run;
  }

  void reset()   { m_current = -1; m_used = 0; }
  void release() { m_chunks.clear(); reset(); }

private:
  std::vector<std::unique_ptr<T[]>> m_chunks;
  int    m_current = -1;
  size_t m_used    = 0;
};

class BestEncInfoCache
{
private:
  const PreCalcValues* m_pcv;
  // The stored result of every CU size and position inside the CTU being encoded, or null. A result
  // only matches a CU of the same picture and position, so none outlives the CTU it was stored for,
  // and init() empties the slots of the previous CTU and reuses their storage.
  BestEncodingInfo*    m_bestEncInfo[6][6][MAX_CU_SIZE >> MIN_CU_LOG2][MAX_CU_SIZE >> MIN_CU_LOG2];
  std::vector<BestEncodingInfo**>           m_filledSlots;
  ReusableChunkArena<BestEncodingInfo, 256> m_entryArena;
  ReusableChunkArena<TCoeffSig, 131072>     m_coeffArena;
  ReusableChunkArena<Mv, 4096>              m_dmvrMvArena;
  ChromaFormat         m_chFmt;
  CodingStructure      m_dummyCS;
  XUCache              m_dummyCache;

  BestEncodingInfo*    xNewEntry( const int wIdx, const int hIdx );

  bool                 m_reuseCuResults;

public:
  BestEncInfoCache() : m_pcv( nullptr ), m_chFmt( CHROMA_420 ), m_dummyCS( m_dummyCache, nullptr ), m_reuseCuResults( false ) {}
  ~BestEncInfoCache() { destroy(); }

  void create           ( const bool reuseCuResults, const ChromaFormat chFmt, int ctuSize );
  void destroy          ();
  void init             ( const Slice &slice );
  bool setCsFrom        (       CodingStructure& cs, const Partitioner& partitioner ) const;
  bool setFromCs        ( const CodingStructure& cs, const Partitioner& partitioner );
  bool isReusingCuValid ( const CodingStructure &cs, const Partitioner &partitioner, int qp );
};

//////////////////////////////////////////////////////////////////////////
// ComprCUCtx - the state of one CU level of EncCu::xCompressCU: what the tests of the CU found so far,
//              which steers the tests that follow (EncCu::xTry*Mode, EncCu::xTrySplit)
//////////////////////////////////////////////////////////////////////////

struct ComprCUCtx
{
  ComprCUCtx() = default;

  ComprCUCtx( const uint32_t _maxDepth, CodedCUInfo* _relatedCU )
    : maxDepth      ( _maxDepth  )
    , relatedCU     ( _relatedCU )
  {
  }

  unsigned          maxDepth             = 0;
  CodedCUInfo*      relatedCU            = nullptr;          // the cached info of the CU's area (CacheBlkInfoCtrl)
  bool              qtEnforced           = false;            // the QT split is enforced (min. depth): no other mode is tested
  // the best result so far (EncCu::xCheckBestMode)
  CodingStructure*  bestCS               = nullptr;
  CodingUnit*       bestCU               = nullptr;
  TransformUnit*    bestTU               = nullptr;
  bool              bestIsSplit          = false;            // the best result is a split's
  // what the non-split modes found
  double            bestCostBeforeSplit  = MAX_DOUBLE;
  bool              bestNsIsIntra        = false;            // the best non-split mode is intra
  bool              isBestNoSplitSkip    = false;
  bool              nonSkipWasTested     = false;            // an inter mode without skip was tested
  bool              intraWasTested       = false;
  Distortion        interHad             = MAX_DISTORTION;
  double            bestCostNoImv        = MAX_DOUBLE * .5;  // the best motion search result (AMVRspeed)
  // FastAMVR: the motion search with quarter-sample MVDs and equal bi-prediction weights
  double            meCost               = MAX_DOUBLE;       // its best RD cost, MAX_DOUBLE where it has none
  int               meLargestMvd         = -1;               // the largest MVD component of its result in quarter samples, -1 where it has none
  // what steers the split modes
  double            bestCostVertSplit    = MAX_DOUBLE;
  double            bestCostHorzSplit    = MAX_DOUBLE;
  int               maxQtSubDepth        = 0;
  int               doMoreSplits         = 3;
  bool              qtBeforeBt           = false;
  bool              doTriHorzSplit       = true;
  bool              doTriVertSplit       = true;
  bool              didQuadSplit         = false;
  bool              didHorzSplit         = false;
  bool              didVertSplit         = false;
  bool              doHorChromaSplit     = true;
  bool              doVerChromaSplit     = true;
  bool              doQtChromaSplit      = true;
  // ContentBasedFastQtbt: the gradients of the CU's luma samples
  double            grad_horVal          = 0;
  double            grad_verVal          = 0;
  double            grad_dupVal          = 0;
  double            grad_dowVal          = 0;
};

} // namespace vvenc

//! \}

