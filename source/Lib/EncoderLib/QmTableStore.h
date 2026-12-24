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
/** \file     QmTableStore.h
    \brief    the scaling lists of the tunes' quantization matrices: their quantizer tables and parameter set ids
*/

#pragma once

#include "CommonLib/DepQuant.h"
#include "CommonLib/PsyTune.h"

#include <map>
#include <memory>

namespace vvenc {

// The scaling lists of a set of matrix levels, and the quantizer that owns their tables (for
// Quant::adoptScalingListsOf)
struct QmTables
{
  QmScalingLists            lists;
  std::unique_ptr<DepQuant> owner;
};

// The quantizer tables (scales, inverse scales, RDOQ error scales) of the sets of scaling lists the pictures being
// coded use, about 12 MB per combination of matrix levels. The pictures hold them (Picture::qmTables) until their
// access unit is written; a combination's tables are built by the first picture that needs them while no other
// picture holds them, and freed with the last picture holding them. A member of EncGOP, used by its picture setups
// (EncSlice::initPic), which run one at a time; see QmTableStore.cpp.
class QmTableStore
{
public:
  std::shared_ptr<const QmTables> tablesOf( const QmLevels& levels, const int maxLog2TrDynamicRange[MAX_NUM_CH], const BitDepths& bitDepths );

private:
  std::map<int, std::weak_ptr<const QmTables>> m_tablesOfLevels;   // by QmLevels::key
};

// The scaling-list parameter sets of the stream. VVC has 8 of them, fewer than the level combinations, so an id is
// given the lists of the picture that needs them, in decoding order: a picture reuses an id that holds its lists when
// that parameter set was sent after the last random access point and in a temporal layer not above the picture's (a
// decoder that drops the higher layers still has it); else its lists are sent with it, in the id that holds them
// already or in the one unused the longest.
class ScalingListApsIds
{
public:
  // the id for a picture in decoding order; send: the parameter set has to be written with this picture
  int assign( const QmLevels& levels, int temporalId, bool randomAccessPoint, bool& send );

private:
  static constexpr int NUM_IDS = 8;
  struct Slot
  {
    bool     sent       = false;
    QmLevels levels;
    int      temporalId = 0;
    int64_t  lastUse    = -1;
  };
  Slot    m_slots[NUM_IDS];
  int64_t m_numPictures = 0;
};

} // namespace vvenc
