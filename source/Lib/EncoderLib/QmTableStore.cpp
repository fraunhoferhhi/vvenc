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
EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT
OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY
OF SUCH DAMAGE.


------------------------------------------------------------------------------------------- */
/** \file     QmTableStore.cpp
    \brief    the scaling lists of the tunes' quantization matrices: their quantizer tables and parameter set ids
*/

#include "QmTableStore.h"

#include <cstring>

namespace vvenc {

// VVC's list ids (H.266 Table 38): by the block's longer side, then intra before inter, then the component. 2x2 blocks
// are inter chroma only (ids 0, 1); a 64-sample side has lists for luma only (26, 27), chroma takes its 32x32 lists.
// AV1 has one matrix per plane type and size for intra and inter blocks alike, and none below 4x4 (the 2x2 lists are
// its 4x4 chroma matrix, halved in resolution).
static void buildQmScalingLists( const QmLevels& levels, QmScalingLists& lists )
{
  static constexpr int NEUTRAL = 16;
  std::memset( lists.entries, NEUTRAL, sizeof( lists.entries ) );
  std::memset( lists.dc,      NEUTRAL, sizeof( lists.dc ) );

  const int levelOfComp[3] = { levels.luma, levels.cb, levels.cr };
  for( int comp = 0; comp < 3; comp++ )
  {
    if( levelOfComp[comp] >= NUM_AV1_QM_LEVELS - 1 )
    {
      continue;   // AV1's last level: no matrix
    }
    const Av1QmLists& av1 = g_av1QmLists[levelOfComp[comp]][comp > 0 ? 1 : 0];
    for( int inter = 0; inter < 2; inter++ )
    {
      const int idInClass = 3 * inter + comp;
      if( comp > 0 && inter )
      {
        std::memcpy( lists.entries[comp - 1], av1.list2x2, sizeof( av1.list2x2 ) );
      }
      std::memcpy( lists.entries[2 + idInClass],  av1.list4x4,   sizeof( av1.list4x4 ) );
      std::memcpy( lists.entries[8 + idInClass],  av1.list8x8,   sizeof( av1.list8x8 ) );
      std::memcpy( lists.entries[14 + idInClass], av1.list16x16, sizeof( av1.list16x16 ) );
      std::memcpy( lists.entries[20 + idInClass], av1.list32x32, sizeof( av1.list32x32 ) );
      lists.dc[idInClass]     = av1.dc[0];
      lists.dc[6 + idInClass] = av1.dc[1];
      if( comp == 0 )
      {
        std::memcpy( lists.entries[26 + inter], av1.list64x64, sizeof( av1.list64x64 ) );
        lists.dc[12 + inter] = av1.dc[2];
      }
    }
  }
}

// No lock: the store's only caller is EncSlice::initPic, in the picture setups of one EncGOP, and those run one at a
// time in start order, each after the previous one has finished (EncGOP::xEncodePicture: a setup task is ready only
// when m_numSetupsDone, an atomic counted up at the end of the previous setup, has reached its number; without setup
// tasks the setups run on the calling thread). The last holder may let go on any thread (shared_ptr's count is atomic).
// The quantizers of the CTU coders (EncCu) keep raw pointers into the tables they adopted for a picture
// (Quant::adoptScalingListsOf) after it is done, so freed tables may be pointed to: nothing reads them before the
// coder's next picture adopts its own tables (EncCu::initSlice).
std::shared_ptr<const QmTables> QmTableStore::tablesOf( const QmLevels& levels, const int maxLog2TrDynamicRange[MAX_NUM_CH], const BitDepths& bitDepths )
{
  std::weak_ptr<const QmTables>& held = m_tablesOfLevels[levels.key()];
  std::shared_ptr<const QmTables> tables = held.lock();
  if( !tables )
  {
    auto built = std::make_shared<QmTables>();
    buildQmScalingLists( levels, built->lists );
    built->owner.reset( new DepQuant( nullptr, true, true ) );
    built->owner->setQmScalingLists( &built->lists );
    built->owner->setFlatScalingList( maxLog2TrDynamicRange, bitDepths );
    tables = built;
    held   = tables;
  }
  return tables;
}

int ScalingListApsIds::assign( const QmLevels& levels, int temporalId, bool randomAccessPoint, bool& send )
{
  if( randomAccessPoint )
  {
    for( Slot& slot : m_slots )
    {
      slot.sent = false;   // a decoder that starts here has none of the earlier parameter sets
    }
  }
  int id = -1;
  for( int i = 0; i < NUM_IDS && id < 0; i++ )
  {
    if( m_slots[i].sent && m_slots[i].levels == levels )
    {
      id = i;
    }
  }
  send = id < 0 || m_slots[id].temporalId > temporalId;
  if( id < 0 )
  {
    id = 0;
    for( int i = 1; i < NUM_IDS; i++ )
    {
      const bool unusedBefore = !m_slots[i].sent && m_slots[id].sent;
      const bool olderUse     = m_slots[i].sent == m_slots[id].sent && m_slots[i].lastUse < m_slots[id].lastUse;
      if( unusedBefore || olderUse )
      {
        id = i;
      }
    }
  }
  Slot& slot = m_slots[id];
  if( send )
  {
    slot.sent       = true;
    slot.levels     = levels;
    slot.temporalId = temporalId;
  }
  slot.lastUse = m_numPictures++;
  return id;
}

} // namespace vvenc
