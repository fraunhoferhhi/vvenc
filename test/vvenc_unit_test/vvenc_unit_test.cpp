/* -----------------------------------------------------------------------------
The copyright in this software is being made available under the Clear BSD
License, included below. No patent rights, trademark rights and/or
other Intellectual Property Rights other than the copyrights concerning
the Software are granted under this license.

The Clear BSD License

Copyright (c) 2024-2026, Fraunhofer-Gesellschaft zur Förderung der angewandten Forschung e.V. & The VVenC Authors.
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

/**
  \ingroup vvenclibtest
  \file    vvenclibtest.cpp
  \brief   This vvenclibtest.cpp file contains the main entry point of the test application.
*/

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <condition_variable>
#include <iostream>
#include <limits.h>
#include <memory>
#include <mutex>
#include <numeric>
#include <random>
#include <set>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <thread>
#include <time.h>
#include <vector>

#include "CommonLib/AdaptiveLoopFilter.h"
#include "CommonLib/LoopFilter.h"
#include "CommonLib/AffineGradientSearch.h"
#include "CommonLib/CommonDef.h"
#include "CommonLib/DepQuant.h"
#include "CommonLib/InterPrediction.h"
#include "CommonLib/IntraPrediction.h"
#include "CommonLib/MCTF.h"
#include "CommonLib/RdCost.h"
#include "CommonLib/SampleAdaptiveOffset.h"
#include "CommonLib/Slice.h"
#include "CommonLib/TrQuant.h"
#include "CommonLib/TrQuant_EMT.h"
#include "CommonLib/TypeDef.h"
#include "CommonLib/Unit.h"
#include "CommonLib/UnitTools.h"

#include "EncoderLib/EncAdaptiveLoopFilter.h"
#include "EncoderLib/EncGOP.h"
#include "EncoderLib/EncSlice.h"
#include "EncoderLib/CuTree.h"
#include "EncoderLib/GOPCfg.h"
#include "EncoderLib/BvSearchOps.h"
#include "EncoderLib/SEIFilmGrainAnalyzer.h"

#include "apputils/ParseArg.h"
#include "Utilities/MsgLog.h"
#include "vvenc/vvenc.h"

using namespace vvenc;
namespace po = apputils::program_options;

#define NUM_CASES 100

static bool g_fastUnitTest = false;
static std::string g_simdExtension;   // the SIMD extension the tests run with, e.g. "AVX2" or "SCALAR"

template<typename T, typename U>
static inline U abs_diff( const T value1, const T value2 )
{
  return static_cast<U>( value1 > value2 ? value1 - value2 : value2 - value1 );
}

// Selects a tolerance from the reference value range:
// max( minTolerance, abs(ref) * relTolerance ), optionally capped by maxTolerance.
// If maxTolerance is omitted or zero, no upper cut off is applied.
template<typename T, typename U>
static inline U scaled_tolerance( const T ref, const T opt, U minTolerance, U relTolerance, U maxTolerance = U( 0 ) )
{
  CHECK( maxTolerance > U( 0 ) && minTolerance > maxTolerance,
         "Minimum tolerance must be less than or equal to maximum tolerance" );

  double tolerance = std::fabs( static_cast<double>( ref ) ) * relTolerance;
  const double minimum = static_cast<double>( minTolerance );
  const double maximum = static_cast<double>( maxTolerance );

  tolerance = tolerance > minimum ? tolerance : minimum;
  return static_cast<U>( maximum > 0.0 && tolerance > maximum ? maximum : tolerance );
}

template<typename T, typename U = T>
static inline bool compare_value( const std::string& context, const T ref, const T opt, U minTolerance = U( 0 ),
                                  U relTolerance = U( 0 ), U maxTolerance = U( 0 ) )
{
  const U tolerance =
      relTolerance > U( 0 ) ? scaled_tolerance( ref, opt, minTolerance, relTolerance, maxTolerance ) : minTolerance;
  if( abs_diff<T, U>( ref, opt ) > tolerance )
  {
    std::cerr << "failed: " << context << "\n"
              << "  mismatch:  ref=" << +ref << "  opt=" << +opt << "\n";
    return false;
  }
  return true;
}

template<typename T, typename U = T>
static inline bool compare_values_1d( const std::string& context, const T* ref, const T* opt, unsigned length,
                                      U minTolerance = U( 0 ), U relTolerance = U( 0 ), U maxTolerance = U( 0 ) )
{
  for( unsigned idx = 0; idx < length; ++idx )
  {
    const U tolerance = relTolerance > U( 0 )
                            ? scaled_tolerance( ref[idx], opt[idx], minTolerance, relTolerance, maxTolerance )
                            : minTolerance;
    if( abs_diff<T, U>( ref[idx], opt[idx] ) > tolerance )
    {
      std::cout << "failed: " << context << "\n"
                << "  mismatch:  ref[" << idx << "]=" << +ref[idx] << "  opt[" << idx << "]=" << +opt[idx] << "\n";
      return false;
    }
  }
  return true;
}

template<typename T, typename U = T>
static inline bool compare_values_2d( const std::string& context, const T* ref, const T* opt, unsigned rows,
                                      unsigned cols, unsigned stride = 0, U minTolerance = U( 0 ),
                                      U relTolerance = U( 0 ), U maxTolerance = U( 0 ) )
{
  stride = stride != 0 ? stride : cols;

  for( unsigned row = 0; row < rows; ++row )
  {
    for( unsigned col = 0; col < cols; ++col )
    {
      unsigned idx = row * stride + col;
      const U tolerance = relTolerance > U( 0 )
                              ? scaled_tolerance( ref[idx], opt[idx], minTolerance, relTolerance, maxTolerance )
                              : minTolerance;
      if( abs_diff<T, U>( ref[idx], opt[idx] ) > tolerance )
      {
        std::cout << "failed: " << context << "\n"
                  << "  mismatch:  ref[" << row << "*" << stride << "+" << col << "]=" << +ref[idx] << "  opt[" << row
                  << "*" << stride << "+" << col << "]=" << +opt[idx] << "\n";
        return false;
      }
    }
  }
  return true;
}

template<typename T>
class MinMaxGenerator
{
public:
  explicit MinMaxGenerator( unsigned bits, bool is_signed = true )
  {
    if( is_signed )
    {
      T half = 1 << ( bits - 1 );
      m_min = -half;
      m_max =  half - 1;
    }
    else
    {
      m_min = 0;
      m_max = ( 1 << bits ) - 1;
    }
  }

  T operator()() const
  {
    return ( rand() & 1 ) ? m_max : m_min;
  }

  std::string input_type() const
  {
    return "MinOrMax";
  }

private:
  T m_min;
  T m_max;
};

// Produces what the first pass of a 2D luma interpolation outputs: the signed intermediate values that the second pass
// and PelBufferOps::addAvg read. With 'extremes', most outputs come from samples that are 0 under the negative taps and
// the maximum under the positive ones (or the other way round), so they reach the largest overshoot real edges give.
class FirstPassGenerator
{
public:
  FirstPassGenerator( unsigned bd, bool extremes ) : m_bd( bd ), m_extremes( extremes )
  {
  }

  Pel operator()() const
  {
    const int maxVal = ( 1 << m_bd ) - 1;
    const int shift  = IF_FILTER_PREC - ( IF_INTERNAL_PREC - ( int )m_bd );
    const TFilterCoeff* coeff = InterpolationFilter::m_lumaFilter[rand() % LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS];
    const bool up = rand() & 1;

    int sum = 0;
    for( int k = 0; k < NTAPS_LUMA; k++ )
    {
      int pel = rand() & maxVal;
      if( m_extremes && ( rand() & 3 ) != 0 )
      {
        pel = ( ( coeff[k] > 0 ) == up ) ? maxVal : 0;
      }
      sum += coeff[k] * pel;
    }
    return ( Pel )( ( sum - ( IF_INTERNAL_OFFS << shift ) ) >> shift );
  }

  std::string input_type() const
  {
    return m_extremes ? "FirstPassExtremes" : "FirstPassRand";
  }

private:
  unsigned m_bd;
  bool m_extremes;
};

template<typename T>
class ConstantGenerator
{
public:
  explicit ConstantGenerator( T val ) : val( val )
  {
  }

  T operator()() const
  {
    return val;
  }

  std::string input_type() const
  {
    return "Constant";
  }

private:
  T val;
};

template<typename T>
class InputGenerator
{
public:
  explicit InputGenerator( unsigned bits, bool is_signed = true ) : m_bits( bits ), m_signed( is_signed )
  {
  }

  T operator()() const
  {
    if( !m_signed )
    {
      return static_cast<T>( rand() & ( ( 1 << m_bits ) - 1 ) );
    }
    else
    {
      return ( rand() & ( ( 1 << m_bits ) - 1 ) ) - ( 1 << m_bits >> 1 );
    }
  }

  std::string input_type() const
  {
    return "Rand";
  }

private:
  unsigned m_bits;
  bool m_signed;
};

template<typename T>
class TrafoGenerator
{
public:
  explicit TrafoGenerator( unsigned bits ) : m_bits( bits )
  {
  }

  T operator()() const
  {
    return ( rand() & ( ( 1 << m_bits ) - 1 ) ) - ( 1 << m_bits >> 1 );
  }

private:
  unsigned m_bits;
};

class DimensionGenerator
{
public:
  unsigned get( unsigned min, unsigned max, unsigned mod = 1 ) const
  {
    CHECK( max < min, "max should be >= min" );
    CHECK( mod == 0, "mod must be >= 1" );                   // Avoids div by 0.
    CHECK( min == 0 && max == UINT_MAX, "range too large" ); // Avoids (max-min+1)==0.
    unsigned ret = rand() % ( max - min + 1 ) + min;
    ret -= ret % mod;
    return ret;
  }

  template<typename T>
  T getOneOf( const std::vector<T>& values ) const
  {
    CHECK( values.empty(), "getOneOf: values vector must not be empty" );
    return values[rand() % values.size()];
  }
};

class FloatGenerator
{
public:
  FloatGenerator( float min_val, float max_val ) : m_min( min_val ), m_max( max_val )
  {
  }

  float operator()() const
  {
    const float scale = float( rand() ) / float( RAND_MAX );
    return m_min + ( m_max - m_min ) * scale;
  }

private:
  float m_min;
  float m_max;
};

#if ENABLE_SIMD_OPT_QUANT
static bool check_one_checkAllRdCostsOdd1( DepQuant* ref, DepQuant* opt, DQIntern::ScanPosType spt, int64_t pq_a_dist,
                                           int64_t pq_b_dist, DQIntern::Decisions& decisions_ref,
                                           DQIntern::Decisions& decisions_opt, const DQIntern::StateMem& state,
                                           const std::string& context )
{
  ref->m_checkAllRdCostsOdd1( spt, pq_a_dist, pq_b_dist, decisions_ref, state );
  opt->m_checkAllRdCostsOdd1( spt, pq_a_dist, pq_b_dist, decisions_opt, state );

  bool passed = true;
  passed = compare_values_1d( context + " rdCost", decisions_ref.rdCost, decisions_opt.rdCost, 4 ) && passed;
  passed = compare_values_1d( context + " absLevel", decisions_ref.absLevel, decisions_opt.absLevel, 4 ) && passed;
  passed = compare_values_1d( context + " prevId", decisions_ref.prevId, decisions_opt.prevId, 4 ) && passed;
  return passed;
}

static bool check_checkAllRdCostsOdd1( DepQuant* ref, DepQuant* opt, unsigned num_cases )
{
  printf( "Testing DepQuant::checkAllRdCostsOdd1\n" );

  InputGenerator<TCoeff> g4{ 4, /*is_signed=*/false };
  InputGenerator<TCoeff> g20{ 20, /*is_signed=*/false };
  InputGenerator<TCoeff> g31{ 31 };
  InputGenerator<TCoeff> g_dist{ 20 };
  DimensionGenerator rng;

  DQIntern::Decisions decisions_ref;
  DQIntern::Decisions decisions_opt;
  DQIntern::StateMem state;
  BinFracBits sigBuf[4][DQIntern::RateEstimator::sm_maxNumSigCtx];

  bool passed = true;

  auto setup_state_and_decisions = [&]
  {
    for( int j = 0; j < 4; ++j )
    {
      // Init state.
      state.rdCost[j] = DQIntern::rdCostInit;
      state.ctx.cff[j] = 0;
      state.ctx.sig[j] = 0;
      state.numSig[j] = 0;
      state.refSbbCtxId[j] = -1;
      state.remRegBins[j] = 4;
      state.m_goRicePar[j] = 0;
      state.m_goRiceZero[j] = 0;
      state.sbbBits0[j] = 0;
      state.sbbBits1[j] = 0;
      state.m_sigFracBitsArray[j] = sigBuf[j];
    }

    state.cffBitsCtxOffset = rng.getOneOf<int>( { 1, 6, 11, 16 } );
    for( int j = 0; j < 4; ++j )
    {
      state.ctx.sig[j] = rng.get( 0, DQIntern::RateEstimator::sm_maxNumSigCtx - 1 );
      // The X86 implementation assumes that the ctx.cff[i] values are in the range [cffBitsCtxOffset,
      // cffBitsCtxOffset + 4].
      state.ctx.cff[j] = rng.get( state.cffBitsCtxOffset, state.cffBitsCtxOffset + 4 );

      for( int k = 0; k < DQIntern::RateEstimator::sm_maxNumSigCtx; ++k )
      {
        sigBuf[j][k].intBits[0] = g20();
        sigBuf[j][k].intBits[1] = g20();
      }
    }

    std::generate( state.rdCost, state.rdCost + 4, g31 );
    std::generate( state.sbbBits1, state.sbbBits1 + 4, g20 );
    std::generate( state.numSig, state.numSig + 4, g4 );
    std::generate( state.cffBits1, state.cffBits1 + DQIntern::RateEstimator::sm_maxNumGtxCtx + 3, g20 );

    for( int j = 0; j < 4; ++j )
    {
      decisions_ref.rdCost[j] = decisions_opt.rdCost[j] = DQIntern::rdCostInit >> 2;

      // These are expected to be updated by checkAllRdCostsOdd1, so the initial values don't matter.
      // Assign different values between ref and opt so they will fail by default.
      decisions_ref.absLevel[j] = decisions_ref.prevId[j] = -1;
      decisions_opt.absLevel[j] = decisions_opt.prevId[j] = -2;
    }
  };

  for( unsigned i = 0; i < std::max( 1u, num_cases / 5 ); ++i )
  {
    for( DQIntern::ScanPosType spt : { DQIntern::SCAN_ISCSBB, DQIntern::SCAN_SOCSBB, DQIntern::SCAN_EOCSBB } )
    {
      std::ostringstream sstm;
      const char* spt_str = spt == DQIntern::SCAN_ISCSBB   ? "ISC_SBB"
                            : spt == DQIntern::SCAN_SOCSBB ? "SOC_SBB"
                                                           : "EOC_SBB";
      sstm << "DepQuant checkAllRdCostsOdd1 scanPosType=" << spt_str;

      // Test 1: Test with random inputs.
      setup_state_and_decisions();

      const int64_t pq_a_dist = g_dist();
      const int64_t pq_b_dist = g_dist();

      passed = check_one_checkAllRdCostsOdd1( ref, opt, spt, pq_a_dist, pq_b_dist, decisions_ref, decisions_opt, state,
                                              sstm.str() + " random" ) &&
               passed;

      // Test 2: Keep the total candidate costs so close that any one small mistake in the accumulated RDCost
      // calculation can change the selected path. It is not just about closeness, but about the whole sum being
      // sensitive. Make the final candidate costs (rdCostA and rdCostZ across lanes/destinations) close enough that the
      // comparison becomes sensitive (differ by 0 or 1 or 2).
      // Cover mixed close-call cases as well as the three explicit close-sum outcomes: A wins, Z wins, and exact ties.
      struct SensitiveSumCase
      {
        int64_t pq_a_dist;
        int64_t pq_b_dist;
        int sig_cost_z;
        int sig_cost_a;
        int cff_cost;
        int offset;
        const char* name;
      };

      for( const SensitiveSumCase tc :
           { SensitiveSumCase{ 1, 1, 4, 2, 0, 0, " A wins" },
             SensitiveSumCase{ 1, 0, 2, 2, 1, 0, " Z wins" },
             SensitiveSumCase{ 1, 1, 3, 2, 0, 0, " A and Z ties" },
             SensitiveSumCase{ 1, 1, 4, 2, 1, 1, " mixed case 1" },
             SensitiveSumCase{ 1, 2, 4, 2, 0, 1, " mixed case 2" } } )
      {
        setup_state_and_decisions();

        // With tc.offset == 0 the input is flat; state.rdCost = { base, base, base, base }.
        // With tc.offset == 1 the input becomes state.rdCost = { base, base + 1, base + 2, base + 3 }.
        const int64_t base_rd_cost = g31();
        for( int j = 0; j < 4; ++j )
        {
          state.rdCost[j] = base_rd_cost + j * tc.offset;
          state.sbbBits1[j] = tc.offset ? ( j & 1 ) : 1;
          state.numSig[j] = 1;

          state.ctx.sig[j] = 0;
          state.ctx.cff[j] = state.cffBitsCtxOffset;

          sigBuf[j][0].intBits[0] = tc.sig_cost_z;
          sigBuf[j][0].intBits[1] = tc.sig_cost_a;
          state.cffBits1[state.ctx.cff[j]] = tc.cff_cost;
        }

        passed = check_one_checkAllRdCostsOdd1( ref, opt, spt, tc.pq_a_dist, tc.pq_b_dist, decisions_ref, decisions_opt,
                                                state, sstm.str() + " sensitive_sum" + tc.name ) &&
                 passed;
      }
    }

    // Test 3: SCAN_EOCSBB cases with mixed numSig == 0 or 1 to verify handling of the numSig == 0 vs. numSig > 0 cases.
    std::ostringstream sstm;
    sstm << "DepQuant checkAllRdCostsOdd1 scanPosType=EOC_SBB";

    for( int pattern : { 0, 1 } )
    {
      setup_state_and_decisions();

      const int64_t pq_a_dist = g_dist();
      const int64_t pq_b_dist = g_dist();
      // pattern 0 -> indices 0 and 2 are zero, pattern 1 -> indices 1 and 3 are zero.
      for( int j = 0; j < 4; ++j )
      {
        state.numSig[j] = ( j & 1 ) ^ pattern; // 0,1,0,1 or 1,0,1,0.
      }

      passed = check_one_checkAllRdCostsOdd1( ref, opt, DQIntern::SCAN_EOCSBB, pq_a_dist, pq_b_dist, decisions_ref,
                                              decisions_opt, state, sstm.str() + " numSig-01mixed" ) &&
               passed;
    }
  }

  // Test 4: every combination of "decision k takes its second candidate". With all bits 0 and SCAN_ISCSBB, decision 0
  // takes it if rdCost[0] - rdCost[1] > pq_b_dist and decision 2 if rdCost[0] - rdCost[1] > -pq_b_dist; decisions 1 and 3
  // the same with rdCost[2] - rdCost[3] and pq_a_dist. Each row gives one of the four outcomes of such a pair:
  // ( cost difference, distance ) for ( neither, only decision 2 or 3, only decision 0 or 1, both ). A negative distance
  // does not occur in encodes but is a valid input to both implementations.
  static const int64_t pairSetup[4][2] = { { -100, 10 }, { 0, 10 }, { 0, -10 }, { 100, 10 } };
  std::set<int> outcomes;
  for( int mask = 0; mask < 16; mask++ )   // bit k: decision k takes its second candidate
  {
    setup_state_and_decisions();
    for( int j = 0; j < 4; ++j )
    {
      state.ctx.sig[j]  = 0;
      state.ctx.cff[j]  = state.cffBitsCtxOffset;
      state.sbbBits1[j] = 0;
      sigBuf[j][0].intBits[0] = sigBuf[j][0].intBits[1] = 0;
    }
    state.cffBits1[state.cffBitsCtxOffset] = 0;

    const int64_t* pair02 = pairSetup[( mask & 1 ) * 2 + ( ( mask >> 2 ) & 1 )];
    const int64_t* pair13 = pairSetup[( ( mask >> 1 ) & 1 ) * 2 + ( ( mask >> 3 ) & 1 )];
    state.rdCost[0] = 1000 + pair02[0];
    state.rdCost[1] = 1000;
    state.rdCost[2] = 1000 + pair13[0];
    state.rdCost[3] = 1000;

    passed = check_one_checkAllRdCostsOdd1( ref, opt, DQIntern::SCAN_ISCSBB, pair13[1], pair02[1], decisions_ref,
                                            decisions_opt, state,
                                            "DepQuant checkAllRdCostsOdd1 all choices mask=" + std::to_string( mask ) ) &&
             passed;
    int outcome = 0;
    for( int k = 0; k < 4; k++ )
    {
      outcome = outcome * 8 + decisions_ref.absLevel[k] * 4 + decisions_ref.prevId[k];
    }
    outcomes.insert( outcome );
  }
  if( outcomes.size() != 16 )
  {
    printf( "DepQuant checkAllRdCostsOdd1 all choices: only %d of the 16 outcomes reached\n", int( outcomes.size() ) );
    passed = false;
  }

  return passed;
}

static bool check_one_checkAllRdCosts( DepQuant* ref, DepQuant* opt, DQIntern::ScanPosType spt, const DQIntern::PQData* pqData,
                                       const DQIntern::StateMem& state, const std::string& context, bool ge4 = false )
{
  DQIntern::Decisions decisions_ref;
  DQIntern::Decisions decisions_opt;
  for( int j = 0; j < 4; ++j )
  {
    // The start decisions of a scan position: no candidate yet. absLevel and prevId differ between ref and opt, so a
    // decision left unwritten fails.
    decisions_ref.rdCost[j] = decisions_opt.rdCost[j] = DQIntern::rdCostInit >> 2;
    decisions_ref.absLevel[j] = decisions_ref.prevId[j] = -1;
    decisions_opt.absLevel[j] = decisions_opt.prevId[j] = -2;
  }

  ( ge4 ? ref->m_checkAllRdCostsGe4 : ref->m_checkAllRdCosts )( spt, pqData, decisions_ref, state );
  ( ge4 ? opt->m_checkAllRdCostsGe4 : opt->m_checkAllRdCosts )( spt, pqData, decisions_opt, state );

  bool passed = true;
  passed = compare_values_1d( context + " rdCost", decisions_ref.rdCost, decisions_opt.rdCost, 4 ) && passed;
  passed = compare_values_1d( context + " absLevel", decisions_ref.absLevel, decisions_opt.absLevel, 4 ) && passed;
  passed = compare_values_1d( context + " prevId", decisions_ref.prevId, decisions_opt.prevId, 4 ) && passed;
  return passed;
}

static bool check_checkAllRdCosts( DepQuant* ref, DepQuant* opt, unsigned num_cases )
{
  printf( "Testing DepQuant::checkAllRdCosts\n" );

  InputGenerator<TCoeff> g4{ 4, /*is_signed=*/false };
  InputGenerator<TCoeff> g20{ 20, /*is_signed=*/false };
  InputGenerator<TCoeff> g31{ 31 };
  InputGenerator<TCoeff> g_dist{ 20 };
  DimensionGenerator rng;

  DQIntern::StateMem state;
  BinFracBits sigBuf[4][DQIntern::RateEstimator::sm_maxNumSigCtx];
  DQIntern::CoeffFracBits gtxBuf[DQIntern::RateEstimator::sm_maxNumGtxCtx];
  DQIntern::PQData pqData[4];

  // xDecide calls checkAllRdCosts only when every state has at least 4 regular bins left and pqData[0] and pqData[3]
  // are below level 4, so qIdx is 1, 2 or 3 (its levels are 1 to 3). The four candidates are set up as there.
  auto setup_pq_data = [&]( int qIdx )
  {
    for( int k = 0; k < 4; ++k )
    {
      pqData[( qIdx + k ) & 3].absLevel = ( qIdx + k + 1 ) >> 1;
      pqData[( qIdx + k ) & 3].deltaDist = g_dist();
    }
  };

  auto setup_state = [&]
  {
    state.m_gtxFracBitsArray = gtxBuf;
    for( int j = 0; j < 4; ++j )
    {
      state.rdCost[j] = g31();
      state.remRegBins[j] = 4;
      state.m_goRicePar[j] = 0;
      state.m_goRiceZero[j] = 0;
      state.sbbBits1[j] = g20();
      state.numSig[j] = g4();
      state.ctx.sig[j] = rng.get( 0, DQIntern::RateEstimator::sm_maxNumSigCtx - 1 );
      // any gtx context, repeats included: the cff bits are read through each state's own context
      state.ctx.cff[j] = rng.get( 0, DQIntern::RateEstimator::sm_maxNumGtxCtx - 1 );
      state.m_sigFracBitsArray[j] = sigBuf[j];

      for( int k = 0; k < DQIntern::RateEstimator::sm_maxNumSigCtx; ++k )
      {
        sigBuf[j][k].intBits[0] = g20();
        sigBuf[j][k].intBits[1] = g20();
      }
    }
    for( auto& cff : gtxBuf )
    {
      std::generate( cff.bits, cff.bits + 6, g20 );
    }
  };

  bool passed = true;

  for( unsigned i = 0; i < std::max( 1u, num_cases / 5 ); ++i )
  {
    for( DQIntern::ScanPosType spt : { DQIntern::SCAN_ISCSBB, DQIntern::SCAN_SOCSBB, DQIntern::SCAN_EOCSBB } )
    {
      const char* spt_str = spt == DQIntern::SCAN_ISCSBB   ? "ISC_SBB"
                            : spt == DQIntern::SCAN_SOCSBB ? "SOC_SBB"
                                                           : "EOC_SBB";
      const std::string context = std::string( "DepQuant checkAllRdCosts scanPosType=" ) + spt_str;

      for( int qIdx = 1; qIdx <= 3; ++qIdx )
      {
        // Test 1: random states and candidates.
        setup_state();
        setup_pq_data( qIdx );
        passed = check_one_checkAllRdCosts( ref, opt, spt, pqData, state, context + " random qIdx=" + std::to_string( qIdx ) ) && passed;

        // Test 2: equal costs in every state and one gtx context for all, so that candidates tie and the choice
        // between them must follow the scalar order.
        const int64_t base_rd_cost = g31();
        const int64_t dist = g_dist();
        for( int j = 0; j < 4; ++j )
        {
          state.rdCost[j] = base_rd_cost;
          state.sbbBits1[j] = 1;
          state.numSig[j] = 1;
          state.ctx.sig[j] = 0;
          state.ctx.cff[j] = 0;
          sigBuf[j][0].intBits[0] = 2;
          sigBuf[j][0].intBits[1] = 1;
          pqData[j].deltaDist = dist;
        }
        std::fill( gtxBuf[0].bits, gtxBuf[0].bits + 6, 1 );
        passed = check_one_checkAllRdCosts( ref, opt, spt, pqData, state, context + " ties qIdx=" + std::to_string( qIdx ) ) && passed;
      }
    }

    // Test 3: SCAN_EOCSBB with numSig == 0 in some states, where coding no coefficient is not allowed.
    for( int pattern : { 0, 1 } )
    {
      setup_state();
      setup_pq_data( rng.get( 1, 3 ) );
      for( int j = 0; j < 4; ++j )
      {
        state.numSig[j] = ( j & 1 ) ^ pattern;   // 0,1,0,1 or 1,0,1,0
      }
      passed = check_one_checkAllRdCosts( ref, opt, DQIntern::SCAN_EOCSBB, pqData, state,
                                          "DepQuant checkAllRdCosts scanPosType=EOC_SBB numSig-01mixed" ) && passed;
    }

    // Test 4: checkAllRdCostsGe4, which xDecide calls when pqData[0] or pqData[3] is 4 or more (qIdx 4 gives levels 2 to 4,
    // only pqData[3] >= 4), up to levels past the Rice table's end, with any Rice parameter per state.
    for( DQIntern::ScanPosType spt : { DQIntern::SCAN_ISCSBB, DQIntern::SCAN_SOCSBB, DQIntern::SCAN_EOCSBB } )
    {
      for( int qIdx : { 4, int( rng.get( 4, 12 ) ), int( rng.get( 4, 140 ) ), 2000 } )
      {
        setup_state();
        setup_pq_data( qIdx );
        for( int j = 0; j < 4; ++j )
        {
          state.m_goRicePar[j] = ( int8_t ) rng.get( 0, 3 );
        }
        passed = check_one_checkAllRdCosts( ref, opt, spt, pqData, state,
                                            "DepQuant checkAllRdCostsGe4 scanPosType=" + std::to_string( int( spt ) ) + " qIdx=" + std::to_string( qIdx ), true ) && passed;
      }
    }
  }

  return passed;
}

static bool check_updateStates( DepQuant* ref, DepQuant* opt, unsigned num_cases )
{
  printf( "Testing DepQuant::updateStates\n" );

  InputGenerator<TCoeff> g4{ 4, /*is_signed=*/false };
  InputGenerator<TCoeff> g6{ 6, /*is_signed=*/false };
  InputGenerator<TCoeff> g7{ 7, /*is_signed=*/false };
  InputGenerator<TCoeff> g8{ 8, /*is_signed=*/false };
  InputGenerator<TCoeff> g11{ 11 };
  InputGenerator<TCoeff> g31{ 31 };
  DimensionGenerator rng;

  std::ostringstream sstm;
  sstm << "DepQuant updateStates";

  DQIntern::ScanInfo scanInfo;
  DQIntern::Decisions decisions;
  DQIntern::StateMem curr_ref;
  DQIntern::StateMem curr_opt;

  bool passed = true;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    std::memset( &curr_ref, 0xCD, sizeof( curr_ref ) );
    std::memset( &curr_opt, 0xCD, sizeof( curr_opt ) );

    // The settings below are chosen to satisfy the updateStates() constraints:
    // insidePos = nextInsidePos + 1: position 0 of an SBB goes to updateStatesEOS().
    // All scanInfo.currNbInfoSbb.invInPos are different and smaller than insidePos.
    // scanInfo.currNbInfoSbb.numInv <= std::min(insidePos, 5).
    scanInfo.sbbSize = rng.getOneOf<int8_t>( { 4, 16 } );
    scanInfo.nextInsidePos = rng.get( 0, scanInfo.sbbSize - 2 );
    scanInfo.insidePos = scanInfo.nextInsidePos + 1;
    scanInfo.gtxCtxOffsetNext = ( int8_t )rng.get( 0, 200 );
    scanInfo.sigCtxOffsetNext = ( int8_t )rng.get( 0, 200 );
    scanInfo.currNbInfoSbb.numInv = ( uint8_t )rng.get( 0, std::min<int>( scanInfo.insidePos, 5 ) );

    uint8_t positions[16];
    std::iota( positions, positions + 16, uint8_t( 0 ) );
    scanInfo.currNbInfoSbb.invInMask = 0;
    for( int inv = 0; inv < 5; ++inv )
    {
      scanInfo.currNbInfoSbb.invInPos[inv] = 0;
      if( inv < scanInfo.currNbInfoSbb.numInv )
      {
        std::swap( positions[inv], positions[rng.get( inv, scanInfo.insidePos - 1 )] );
        scanInfo.currNbInfoSbb.invInPos[inv] = positions[inv];
        scanInfo.currNbInfoSbb.invInMask |= uint16_t( 1 << positions[inv] );
      }
    }

    for( int idx = 0; idx < 4; ++idx )
    {
      decisions.prevId[idx] = rng.getOneOf<int8_t>( { -2, -1, 0, 1, 2, 3 } );

      // prevId == -1 indicates this would be the first non-zero coefficient (thus absVal > 0).
      int minLevel = decisions.prevId[idx] >= 0 ? 0 : 1;
      decisions.absLevel[idx] = ( TCoeffSig )rng.get( minLevel, 127 );

      curr_ref.refSbbCtxId[idx] = rng.getOneOf<int8_t>( { -1, 0, 1, 2, 3 } );
    }
    std::generate( decisions.rdCost, decisions.rdCost + 4, g31 );

    curr_ref.initRemRegBins = 4;
    std::generate( curr_ref.numSig, curr_ref.numSig + 4, g6 );
    std::generate( curr_ref.remRegBins, curr_ref.remRegBins + 4, g11 );
    for( int idx = 0; idx < 16; ++idx )
    {
      std::generate( curr_ref.tplAcc[idx], curr_ref.tplAcc[idx] + 4, g8 );
      std::generate( curr_ref.sum1st[idx], curr_ref.sum1st[idx] + 4, g8 );
    }
    // Initialize absVal[i][j] to 0 prior to updateStates() and then seed nonZero for i > insidePos, to
    // ensure that they are shuffled properly (and zeroed for prevId == -1) during updateStates().
    std::fill_n( &curr_ref.absVal[0][0], 16 * 4, 0 );
    for( int pos = scanInfo.insidePos + 1; pos < 16; ++pos )
    {
      std::generate( curr_ref.absVal[pos], curr_ref.absVal[pos] + 4, g7 );
    }

    curr_opt = curr_ref;

    ref->m_updateStates( scanInfo, decisions, curr_ref );
    opt->m_updateStates( scanInfo, decisions, curr_opt );

    passed = compare_value( sstm.str() + " cffBitsCtxOffset", curr_ref.cffBitsCtxOffset, curr_opt.cffBitsCtxOffset ) &&
             passed;
    passed = compare_value( sstm.str() + " anyRemRegBinsLt4", curr_ref.anyRemRegBinsLt4, curr_opt.anyRemRegBinsLt4 ) &&
             passed;
    passed =
        compare_value( sstm.str() + " initRemRegBins", curr_ref.initRemRegBins, curr_opt.initRemRegBins ) && passed;

    for( int idx = 0; idx < 4; ++idx )
    {
      if( decisions.prevId[idx] == -2 )
      {
        continue;
      }
      passed = compare_value( sstm.str() + " rdCost", curr_ref.rdCost[idx], curr_opt.rdCost[idx] ) && passed;
      passed = compare_value( sstm.str() + " numSig", curr_ref.numSig[idx], curr_opt.numSig[idx] ) && passed;
      passed =
          compare_value( sstm.str() + " refSbbCtxId", curr_ref.refSbbCtxId[idx], curr_opt.refSbbCtxId[idx] ) && passed;

      // only what is read later: tplAcc and sum1st at the positions still to come, absVal at this one and above
      const unsigned pos = scanInfo.insidePos;
      passed =
          compare_values_2d( sstm.str() + " tplAcc", &curr_ref.tplAcc[0][idx], &curr_opt.tplAcc[0][idx], pos, 1, 4 ) &&
          passed;
      passed =
          compare_values_2d( sstm.str() + " sum1st", &curr_ref.sum1st[0][idx], &curr_opt.sum1st[0][idx], pos, 1, 4 ) &&
          passed;
      passed =
          compare_values_2d( sstm.str() + " absVal", &curr_ref.absVal[pos][idx], &curr_opt.absVal[pos][idx], 16 - pos, 1, 4 ) &&
          passed;

      if( curr_ref.remRegBins[idx] >= 4 )
      {
        passed =
            compare_value( sstm.str() + " remRegBins", curr_ref.remRegBins[idx], curr_opt.remRegBins[idx] ) && passed;
        passed = compare_value( sstm.str() + " ctx.sig", curr_ref.ctx.sig[idx], curr_opt.ctx.sig[idx] ) && passed;
        passed = compare_value( sstm.str() + " ctx.cff", curr_ref.ctx.cff[idx], curr_opt.ctx.cff[idx] ) && passed;
      }
    }
  }

  return passed;
}

static bool check_updateStatesEOS( DepQuant* ref, DepQuant* opt, unsigned num_cases )
{
  printf( "Testing DepQuant::updateStatesEOS\n" );

  InputGenerator<TCoeff> g4{ 4, /*is_signed=*/false };
  InputGenerator<TCoeff> g6{ 6, /*is_signed=*/false };
  InputGenerator<TCoeff> g8{ 8, /*is_signed=*/false };
  InputGenerator<TCoeff> g11{ 11 };
  InputGenerator<TCoeff> g31{ 31 };
  DimensionGenerator rng;

  std::ostringstream sstm;
  sstm << "DepQuant updateStatesEOS";

  DQIntern::ScanInfo scanInfo;
  DQIntern::Decisions decisions;
  DQIntern::StateMem skip;
  DQIntern::StateMem curr_ref;
  DQIntern::StateMem curr_opt;
  DQIntern::CommonCtx commonCtx_ref;
  DQIntern::CommonCtx commonCtx_opt;

  DQIntern::Rom rom;
  rom.init();
  DQIntern::TUParameters tuPars( rom, 16, 16, CH_C );

  FracBitsAccess fracBitsAccess{ 1 };
  CodingUnit cu;
  TransformUnit tu;
  tu.cu = &cu;

  DQIntern::RateEstimator rateEst;
  DQIntern::RateTablesMemo rateTablesMemo;
  rateEst.initCtx( tuPars, tu, COMP_Cb, fracBitsAccess, rateTablesMemo );

  commonCtx_ref.reset( tuPars, rateEst );
  commonCtx_ref.swap();
  commonCtx_ref.reset( tuPars, rateEst ); // Rebinds m_currSbbCtx/m_prevSbbCtx entries to parts of m_memory.

  commonCtx_opt.reset( tuPars, rateEst );
  commonCtx_opt.swap();
  commonCtx_opt.reset( tuPars, rateEst );

  bool passed = true;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    std::memset( &curr_ref, 0xCD, sizeof( curr_ref ) );
    std::memset( &curr_opt, 0xCD, sizeof( curr_opt ) );

    scanInfo.scanIdx = rng.get( 16, 128, 16 );
    scanInfo.sbbSize = rng.getOneOf<int8_t>( { 4, 16 } );
    scanInfo.numSbb = 16;

    scanInfo.sbbPos = rng.get( 0, scanInfo.numSbb - 1 );
    scanInfo.nextSbbRight = 0;
    scanInfo.nextSbbBelow = 0;
    // as TUParameters sets it: the levels past this SBB that the next SBB's templates reach
    scanInfo.levelsCopySize = std::max<int>( tuPars.m_scanId2NbInfoOut[scanInfo.scanIdx - 1].maxDist - scanInfo.sbbSize, 0 );

    scanInfo.insidePos = 0;
    scanInfo.nextInsidePos = 15;
    scanInfo.gtxCtxOffsetNext = ( int8_t )rng.get( 0, 200 );
    scanInfo.sigCtxOffsetNext = ( int8_t )rng.get( 0, 200 );
    scanInfo.currNbInfoSbb.numInv = 0;
    std::generate( scanInfo.currNbInfoSbb.invInPos, scanInfo.currNbInfoSbb.invInPos + 5, g4 );

    for( int idx = 0; idx < 4; ++idx )
    {
      // prevId >= 4 implies prevId - 4 == idx.
      decisions.prevId[idx] = rng.getOneOf<int8_t>( { -2, -1, 0, 1, 2, 3, int8_t( idx + 4 ) } );

      curr_ref.refSbbCtxId[idx] = rng.getOneOf<int8_t>( { -1, 0, 1, 2, 3 } );
      if( decisions.prevId[idx] >= 4 )
      {
        decisions.absLevel[idx] = 0;
      }
      else
      {
        // prevId == -1 indicates this would be the first non-zero coefficient (thus absVal > 0).
        int minLevel = decisions.prevId[idx] >= 0 ? 0 : 1;
        decisions.absLevel[idx] = ( TCoeffSig )rng.get( minLevel, 127 );
      }
    }
    std::generate( decisions.rdCost, decisions.rdCost + 4, g31 );

    curr_ref.initRemRegBins = 4;
    std::generate( curr_ref.numSig, curr_ref.numSig + 4, g6 );
    std::generate( curr_ref.remRegBins, curr_ref.remRegBins + 4, g11 );
    for( int idx = 0; idx < 16; ++idx )
    {
      std::generate( curr_ref.tplAcc[idx], curr_ref.tplAcc[idx] + 4, g8 );
      std::generate( curr_ref.sum1st[idx], curr_ref.sum1st[idx] + 4, g8 );
    }

    std::generate( skip.remRegBins, skip.remRegBins + 4, g11 );

    std::fill_n( &curr_ref.absVal[0][0], 16 * 4, 0 ); // AbsVal is always set to 0 prior to updateStates.

    curr_opt = curr_ref;

    ref->m_updateStatesEOS( scanInfo, decisions, skip, curr_ref, commonCtx_ref );
    opt->m_updateStatesEOS( scanInfo, decisions, skip, curr_opt, commonCtx_opt );

    uint8_t* refLevels[4];
    uint8_t* optLevels[4];
    commonCtx_ref.getLevelPtrs( scanInfo, refLevels[0], refLevels[1], refLevels[2], refLevels[3] );
    commonCtx_opt.getLevelPtrs( scanInfo, optLevels[0], optLevels[1], optLevels[2], optLevels[3] );

    passed = compare_value( sstm.str() + " cffBitsCtxOffset", curr_ref.cffBitsCtxOffset, curr_opt.cffBitsCtxOffset ) &&
             passed;
    passed = compare_value( sstm.str() + " anyRemRegBinsLt4", curr_ref.anyRemRegBinsLt4, curr_opt.anyRemRegBinsLt4 ) &&
             passed;
    passed =
        compare_value( sstm.str() + " initRemRegBins", curr_ref.initRemRegBins, curr_opt.initRemRegBins ) && passed;

    for( int idx = 0; idx < 4; ++idx )
    {
      passed = compare_value( sstm.str() + " rdCost", curr_ref.rdCost[idx], curr_opt.rdCost[idx] ) && passed;

      if( decisions.prevId[idx] == -2 )
      {
        continue;
      }

      passed = compare_value( sstm.str() + " numSig", curr_ref.numSig[idx], curr_opt.numSig[idx] ) && passed;
      passed =
          compare_value( sstm.str() + " refSbbCtxId", curr_ref.refSbbCtxId[idx], curr_opt.refSbbCtxId[idx] ) && passed;

      if( curr_ref.remRegBins[idx] >= 4 )
      {
        passed =
            compare_value( sstm.str() + " remRegBins", curr_ref.remRegBins[idx], curr_opt.remRegBins[idx] ) && passed;
        passed = compare_value( sstm.str() + " ctx.sig", curr_ref.ctx.sig[idx], curr_opt.ctx.sig[idx] ) && passed;
        passed = compare_value( sstm.str() + " ctx.cff", curr_ref.ctx.cff[idx], curr_opt.ctx.cff[idx] ) && passed;
      }

      passed =
          compare_values_2d( sstm.str() + " tplAcc", &curr_ref.tplAcc[0][idx], &curr_opt.tplAcc[0][idx], 16, 1, 4 ) &&
          passed;
      passed =
          compare_values_2d( sstm.str() + " sum1st", &curr_ref.sum1st[0][idx], &curr_opt.sum1st[0][idx], 16, 1, 4 ) &&
          passed;
      passed =
          compare_values_2d( sstm.str() + " absVal", &curr_ref.absVal[0][idx], &curr_opt.absVal[0][idx], 16, 1, 4 ) &&
          passed;

      passed = compare_values_1d( sstm.str() + " commonCtx.levels stateId=" + std::to_string( idx ), refLevels[idx],
                                  optLevels[idx], scanInfo.sbbSize ) &&
               passed;
    }
  }

  return passed;
}

// Quant::xFindFirstPos (DepQuant's first test position and RDOQ2's sub-block skip): the search starts at the last
// position of the zero-out region (as DepQuant) or at the end of any sub-block below it (as RDOQ2's iScanPos | 15)
template<typename G>
static bool check_one_xFindFirstPos( Quant* ref, Quant* opt, bool zeroOutforThres, G input_generator )
{
  std::ostringstream sstm;
  sstm << "Quant xFindFirstPos" << " zeroOutforThres=" << std::boolalpha << zeroOutforThres;

  DimensionGenerator rng;

  DQIntern::Rom rom;
  rom.init();
  std::vector<TCoeff> tCoeff( 8192 );

  std::generate( tCoeff.begin(), tCoeff.end(), input_generator );

  TCoeff defaultTh = rng.get( 4, 128 );
  int width = rng.getOneOf<int>( { 4, 8, 16, 32, 64 } );
  int height = rng.getOneOf<int>( { 4, 8, 16, 32, 64 } );
  // as DepQuant::quant passes them: 16 for a 32-point side whose upper half is zeroed out (MTS), else 32, so that the
  // test also takes the kernel's skip of positions beyond the zero-out
  const bool zeroOut = rng.get( 0, 1 ) == 1;
  int zeroOutWidth = width == 32 && zeroOut ? 16 : 32;
  int zeroOutHeight = height == 32 && zeroOut ? 16 : 32;
  const int numPos = std::min( width, JVET_C0024_ZERO_OUT_TH ) * std::min( height, JVET_C0024_ZERO_OUT_TH );
  int pos_ref = rng.get( 0, 1 ) ? numPos - 1 : ( int( rng.get( 0, numPos / 16 - 1 ) ) << 4 ) | 15;
  sstm << " width=" << width << " height=" << height << " start=" << pos_ref;

  DQIntern::TUParameters tuPars( rom, width, height, rng.get( 0, 1 ) ? CH_L : CH_C );

  int pos_opt = pos_ref;
  ref->xFindFirstPos( pos_ref, tCoeff.data(), tuPars.m_scanId2BlkPos, tuPars.m_width, tuPars.m_log2SbbWidth, tuPars.m_log2SbbHeight,
                      defaultTh, zeroOutforThres, zeroOutWidth, zeroOutHeight );
  opt->xFindFirstPos( pos_opt, tCoeff.data(), tuPars.m_scanId2BlkPos, tuPars.m_width, tuPars.m_log2SbbWidth, tuPars.m_log2SbbHeight,
                      defaultTh, zeroOutforThres, zeroOutWidth, zeroOutHeight );

  if( pos_ref < 0 )
  {
    // In the not-found case, xQuantDQ only depends on firstTestPos being negative, not on its exact value.
    return compare_value( sstm.str(), pos_ref < 0, pos_opt < 0 );
  }

  return compare_value( sstm.str(), pos_ref, pos_opt );
}

static bool check_xFindFirstPos( Quant* ref, Quant* opt, unsigned num_cases )
{
  printf( "Testing Quant::xFindFirstPos\n" );

  InputGenerator<TCoeff> g12{ 12 };
  InputGenerator<TCoeff> g6{ 6 };

  for( unsigned i = 0; i < num_cases; ++i )
  {
    for( bool zeroOutforThres : { false, true } )
    {
      if( !check_one_xFindFirstPos( ref, opt, zeroOutforThres, g12 ) )
      {
        return false;
      }
    }
    // No coefficients found cases from the subblocks.
    if( !check_one_xFindFirstPos( ref, opt, false, g6 ) )
    {
      return false;
    }
    // Sparse coefficients, as after the last significant one: about one in 64 is above every threshold, so the
    // subblock that stops the search mostly has a single one, at any of its 16 positions.
    auto sparse = [] { return ( rand() & 63 ) ? 0 : ( rand() & 1 ? 200 : -200 ); };
    if( !check_one_xFindFirstPos( ref, opt, false, sparse ) )
    {
      return false;
    }
  }

  return true;
}

// Quant::xAllZeroLevels4x4 (used by RDOQ2's all-zero group test): a 4x4 block in a wider buffer, magnitudes and quantization
// scales whose products fit 32 bits (as the callers guarantee), and a limit around the largest product so that both answers occur
static bool check_xAllZeroLevels4x4( Quant* ref, Quant* opt, unsigned num_cases )
{
  printf( "Testing Quant::xAllZeroLevels4x4\n" );
  DimensionGenerator rng;
  std::vector<TCoeff> buf( 64 * 4 );
  for( unsigned i = 0; i < num_cases; ++i )
  {
    const int stride     = rng.getOneOf<int>( { 4, 8, 16, 32, 64 } );
    const int maxAbs     = rng.getOneOf<int>( { 1, 4, 64, 1024, 32767 } );
    const int quantScale = rng.getOneOf<int>( { 16384, 20560, 26214, 11585, 9118 } );
    int       maxProduct = 0;
    for( int y = 0; y < 4; y++ )
    {
      for( int x = 0; x < stride; x++ )
      {
        const int v = int( rng.get( 0, 2 * maxAbs ) ) - maxAbs;
        buf[y * stride + x] = v;
        if( x < 4 ) maxProduct = std::max( maxProduct, std::abs( v ) * quantScale );
      }
    }
    // just above, at and below the largest product: all zero, not all zero, not all zero
    for( const int zeroLimit : { maxProduct + 1, maxProduct, std::max( 1, maxProduct - quantScale ) } )
    {
      std::ostringstream sstm;
      sstm << "Quant xAllZeroLevels4x4 stride=" << stride << " maxAbs=" << maxAbs << " quantScale=" << quantScale << " zeroLimit=" << zeroLimit;
      const bool r = ref->xAllZeroLevels4x4( buf.data(), stride, quantScale, zeroLimit );
      const bool o = opt->xAllZeroLevels4x4( buf.data(), stride, quantScale, zeroLimit );
      if( !compare_value( sstm.str(), int( r ), int( o ) ) || r != ( maxProduct < zeroLimit ) )
      {
        return false;
      }
    }
  }
  return true;
}

static bool check_dequantCoeffs( DepQuant* ref, DepQuant* opt, unsigned num_cases )
{
  printf( "Testing DepQuant::dequantCoeffs\n" );

  DimensionGenerator rng;
  std::vector<TCoeffSig> levels( MAX_TB_SIZEY * MAX_TB_SIZEY );
  std::vector<TCoeff> recRef( levels.size() ), recOpt( levels.size() );
  std::vector<int> scalingList( levels.size() );

  for( unsigned i = 0; i < num_cases; ++i )
  {
    for( int kind = 0; kind < 5; kind++ )
    {
      const int log2W = rng.get( 1, 6 ), log2H = rng.get( 1, 6 );
      const int width = 1 << log2W, height = 1 << log2H, numCoeff = width * height;
      const ScanElement* scan = getScanOrder( SCAN_GROUPED_4x4, log2W, log2H );
      // mostly inside the coded region (a 64-point transform zeroes the rest), sometimes in the zero-out region
      const int numCoded = std::min( width, JVET_C0024_ZERO_OUT_TH ) * std::min( height, JVET_C0024_ZERO_OUT_TH );
      const int lastScanIdx = rng.get( 0, ( rand() & 7 ) ? numCoded - 1 : numCoeff - 1 );

      // levels: 0: mostly 0 and +-1 (the common case), 1: up to +-255, 2: the 16-bit extremes, 3: full 16-bit range,
      // 4: kind 0 with a scaling list (the x86 kernel's scalar fallback)
      for( int k = 0; k < numCoeff; k++ )
      {
        const int r = rand();
        levels[k] = kind == 1 ? TCoeffSig( ( r & 511 ) - 256 )
                  : kind == 2 ? TCoeffSig( r & 1 ? ( r & 2 ? 32767 : -32768 ) : ( r & 2 ? 32766 : -32767 ) )
                  : kind == 3 ? TCoeffSig( ( ( r & 0x7fff ) << 1 | ( rand() & 1 ) ) - 32768 )
                  : TCoeffSig( ( r & 7 ) < 4 ? 0 : ( r & 7 ) - 5 );
        scalingList[k] = rng.get( 1, 255 ) * rng.get( 40, 72 );
      }
      if( rand() & 1 )
      {
        levels[scan[lastScanIdx].idx] = 0;   // the step is not scaled when the last level is 0 (not in real streams)
      }

      // the real shift range, past the 32-bit products limit at its negative end
      const int shift = rng.get( 0, 22 ) - 10;
      const Intermediate_Int invQScale = g_invQuantScales[rng.get( 0, 1 )][rng.get( 0, SCALING_LIST_REM_NUM - 1 )];
      const int maxLog2TrDynamicRange = rng.getOneOf<int>( { 15, 16, 20 } );
      const TCoeff minTCoeff = -( 1 << maxLog2TrDynamicRange ), maxTCoeff = ( 1 << maxLog2TrDynamicRange ) - 1;
      const int* piDequantCoef = kind == 4 ? scalingList.data() : nullptr;

      std::fill( recRef.begin(), recRef.end(), 0 );
      std::fill( recOpt.begin(), recOpt.end(), 0 );
      ref->m_dequantCoeffs( levels.data(), recRef.data(), scan, lastScanIdx, width, height, shift, invQScale, piDequantCoef, minTCoeff, maxTCoeff );
      opt->m_dequantCoeffs( levels.data(), recOpt.data(), scan, lastScanIdx, width, height, shift, invQScale, piDequantCoef, minTCoeff, maxTCoeff );

      std::ostringstream sstm;
      sstm << "DepQuant dequantCoeffs " << width << "x" << height << " kind=" << kind << " last=" << lastScanIdx
           << " shift=" << shift << " invQScale=" << invQScale << " range=" << maxLog2TrDynamicRange;
      if( !compare_values_1d( sstm.str(), recRef.data(), recOpt.data(), numCoeff ) )
      {
        return false;
      }
    }
  }
  return true;
}

static bool test_DepQuant()
{
  auto ref = std::make_unique<DepQuant>( /*other=*/nullptr,
                                         /*enc=*/true,
                                         /*useScalingLists=*/false,
                                         /*enableOpt=*/false );
  auto opt = std::make_unique<DepQuant>( /*other=*/nullptr,
                                         /*enc=*/true,
                                         /*useScalingLists=*/false,
                                         /*enableOpt=*/true );

  // rdoq, RDOQ for transform skip, the DQ threshold value (as the former defaults) and the sub-block skip limit 1.0
  ref->init( 0, false, 8, VVENC_SET_SBB_SKIP_THR( 1.0 ) );
  opt->init( 0, false, 8, VVENC_SET_SBB_SKIP_THR( 1.0 ) );

  unsigned num_cases = NUM_CASES;
  bool passed = true;

  passed = check_checkAllRdCosts( ref.get(), opt.get(), num_cases ) && passed;
  passed = check_checkAllRdCostsOdd1( ref.get(), opt.get(), num_cases ) && passed;
  passed = check_updateStates( ref.get(), opt.get(), num_cases ) && passed;
  passed = check_updateStatesEOS( ref.get(), opt.get(), num_cases ) && passed;
  passed = check_dequantCoeffs( ref.get(), opt.get(), num_cases ) && passed;

  return passed;
}
#endif // ENABLE_SIMD_OPT_QUANT

#if ENABLE_SIMD_OPT_INTRAPRED
static bool check_IntraPredAngleLuma( IntraPrediction* ref, IntraPrediction* opt, unsigned num_cases )
{
  static constexpr unsigned int bd = 10; // default bit-depth = 10
  ClpRng clpRng{ bd };
  DimensionGenerator dim;
  InputGenerator<Pel> ref_gen{ bd, /*is_signed=*/false }; // unsigned 10-bit

  ptrdiff_t dstStride = MAX_CU_SIZE;
  static constexpr size_t refMain_size = 2 * MAX_CU_SIZE + 3 + 33 * MAX_REF_LINE_IDX;
  static constexpr size_t dstBuf_size = MAX_CU_SIZE * MAX_CU_SIZE;
  std::vector<Pel> refMain( refMain_size );
  std::vector<Pel> dstBuf_ref( dstBuf_size );
  std::vector<Pel> dstBuf_opt( dstBuf_size );

  bool passed = true;

  for( bool useCubic : { true, false } )
  {
    std::ostringstream sstm_test;
    sstm_test << "IntraPrediction::IntraPredAngleLuma" << " useCubic=" << std::boolalpha << useCubic;
    std::cout << "Testing " << sstm_test.str() << '\n';

    for( unsigned n = 0; n < num_cases; n++ )
    {
      int log2width = dim.get( 2, 6 );
      int log2height = dim.get( 2, 6 );
      int width = 1 << log2width;   // min: 4, max: 64
      int height = 1 << log2height; // min: 4, max: 64
      int deltaPos = dim.get( 16, 128 );
      int intraPredAngle = deltaPos;

      std::generate( refMain.begin(), refMain.end(), ref_gen );
      std::fill( dstBuf_ref.begin(), dstBuf_ref.end(), Pel{} );
      std::fill( dstBuf_opt.begin(), dstBuf_opt.end(), Pel{} );

      ref->IntraPredAngleLuma( dstBuf_ref.data(), dstStride, refMain.data(), width, height, deltaPos, intraPredAngle,
                               nullptr, useCubic, clpRng );
      opt->IntraPredAngleLuma( dstBuf_opt.data(), dstStride, refMain.data(), width, height, deltaPos, intraPredAngle,
                               nullptr, useCubic, clpRng );

      std::ostringstream sstm_subtest;
      sstm_subtest << sstm_test.str() << " width=" << width << " height=" << height << " deltaPos=" << deltaPos
                   << " intraPredAngle=" << intraPredAngle;

      passed = compare_values_1d( sstm_subtest.str(), dstBuf_ref.data(), dstBuf_opt.data(), dstBuf_size ) && passed;
    }
  }

  return passed;
}

// CCLM luma downsampling: random sizes (the above row is one chroma row of up to twice the block width), strides and
// left availability; the source has a left margin because the SIMD code reads it also when the left neighbour is
// not available. The whole destination is compared.
static bool check_LMLumaDownsample420( IntraPrediction* ref, IntraPrediction* opt, unsigned num_cases )
{
  printf( "Testing IntraPrediction::LMLumaDownsample420\n" );
  DimensionGenerator rng;
  InputGenerator<Pel> pixels{ 10, /*is_signed=*/false };
  auto anyPel = []() { return Pel( ( rand() << 8 ) ^ rand() ); };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int  width         = rng.get( 1, 128 );
    const int  height        = rng.get( 1, 32 );
    const int  margin        = 8;
    const int  srcStride     = margin + 2 * width + rng.get( 1, 16 );
    const int  dstStride     = width + rng.get( 0, 16 );
    const bool leftAvailable = rng.get( 0, 1 );

    std::vector<Pel> src( srcStride * 2 * height );
    if( i & 1 )
    {
      std::generate( src.begin(), src.end(), anyPel );
    }
    else
    {
      std::generate( src.begin(), src.end(), pixels );
    }
    std::vector<Pel> dstRef( dstStride * height, 0x5a5a ), dstOpt( dstStride * height, 0x5a5a );

    ref->LMLumaDownsample420( src.data() + margin, srcStride, dstRef.data(), dstStride, width, height, leftAvailable );
    opt->LMLumaDownsample420( src.data() + margin, srcStride, dstOpt.data(), dstStride, width, height, leftAvailable );

    std::ostringstream sstm;
    sstm << "LMLumaDownsample420 " << width << "x" << height << " leftAvailable=" << leftAvailable;
    if( !compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), dstStride * height ) )
    {
      return false;
    }
  }
  return true;
}

static bool check_LMLumaDownsampleCollocated420( IntraPrediction& ref, IntraPrediction& opt )
{
  printf( "Testing IntraPrediction::LMLumaDownsampleCollocated420\n" );
  std::mt19937 random{ 10321 };
  const Pel canary = 0x5a5a;
  for( int width : { 1, 2, 3, 4, 7, 8, 12, 15, 16, 31, 32, 64 } )
  {
    for( int height : { 1, 2, 4, 8, 16 } )
    {
      for( bool leftAvailable : { false, true } )
      {
        const int srcStride = 2 * width + int( leftAvailable );
        const int dstStride = width + 5;
        std::vector<Pel> source( ( 2 * height + 1 ) * srcStride );
        std::vector<Pel> above( 2 * width );
        const Pel* src = source.data() + srcStride + int( leftAvailable );
        for( int bitDepth : { 8, 10, 12, 16 } )
        {
          const int offset = bitDepth == 16 ? 32768 : 0;
          const unsigned mask = ( 1u << bitDepth ) - 1;
          const auto sample = [&]() { return Pel( int( random() & mask ) - offset ); };
          std::generate( source.begin(), source.end(), sample );
          std::generate( above.begin(), above.end(), sample );
          for( const Pel* firstAbove : { src, src - srcStride, static_cast<const Pel*>( above.data() ) } )
          {
            std::vector<Pel> expected( height * dstStride + 2, canary );
            std::vector<Pel> actual = expected;
            ref.LMLumaDownsampleCollocated420( src, srcStride, firstAbove, expected.data() + 1, dstStride, width,
                                               height, leftAvailable );
            opt.LMLumaDownsampleCollocated420( src, srcStride, firstAbove, actual.data() + 1, dstStride, width, height,
                                               leftAvailable );
            if( expected != actual )
            {
              printf( "CCLM collocated mismatch at %dx%d bd=%d left=%d\n", width, height, bitDepth, leftAvailable );
              return false;
            }
          }
        }
      }
    }
  }
  return true;
}

// Reference sample smoothing, samples up to 14 bit (the documented range of the SIMD version)
static bool check_IntraFilterRefSamples( IntraPrediction* ref, IntraPrediction* opt, unsigned num_cases )
{
  printf( "Testing IntraPrediction::IntraFilterRefSamples\n" );
  DimensionGenerator rng;
  InputGenerator<Pel> pixels{ 14, /*is_signed=*/false };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int length = rng.get( 1, 260 );
    std::vector<Pel> src( length + 1 );
    std::generate( src.begin(), src.end(), pixels );
    std::vector<Pel> dstRef( length + 1, 0x5a5a ), dstOpt( length + 1, 0x5a5a );
    ref->IntraFilterRefSamples( src.data(), dstRef.data(), length );
    opt->IntraFilterRefSamples( src.data(), dstOpt.data(), length );

    std::ostringstream sstm;
    sstm << "IntraFilterRefSamples length=" << length;
    if( !compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), length + 1 ) )
    {
      return false;
    }
  }
  return true;
}

// The intra kernels with the parameters the encoder gives them, for every block size and bit depth 8 and 10. Samples
// and references are random, at the extremes (0 / max) or a smooth ramp, as in real predictions. Destinations are
// prefilled with the same marker and compared over the whole buffer, so writes outside the block are caught too.
static const int INTRA_LOG2_SIZES[] = { 2, 3, 4, 5, 6 };   // luma blocks 4 .. 64
static const int INTRA_ANG_TABLE[32]     = { 0, 1, 2, 3, 4, 6, 8, 10, 12, 14, 16, 18, 20, 23, 26, 29, 32, 35, 39, 45, 51, 57, 64, 73, 86, 102, 128, 171, 256, 341, 512, 1024 };
static const int INTRA_INV_ANG_TABLE[32] = { 0, 16384, 8192, 5461, 4096, 2731, 2048, 1638, 1365, 1170, 1024, 910, 819, 712, 630, 565,
                                             512, 468, 420, 364, 321, 287, 256, 224, 191, 161, 128, 96, 64, 48, 32, 16 };

static void fillIntraSamples( Pel* buf, size_t n, int bd, int kind )
{
  const int maxVal = ( 1 << bd ) - 1;
  for( size_t i = 0; i < n; i++ )
  {
    buf[i] = kind == 0 ? Pel( rand() & maxVal )
           : kind == 1 ? Pel( ( rand() & 1 ) ? maxVal : 0 )
           :             Pel( std::min<int>( maxVal, int( i * 5 % ( maxVal + 1 ) ) / 2 + ( rand() & 15 ) ) );
  }
}

// IntraPredAngleChroma for every chroma block size and fractional angle (positive and negative, so deltaPos goes
// negative), 10-bit borders (the SSE kernel computes in 16 bits), padded on both sides; every fourth case alternates 0
// and 1023 (the largest neighbour difference); the whole destination is compared.
static bool check_IntraPredAngleChroma( IntraPrediction* ref, IntraPrediction* opt, unsigned num_cases )
{
  printf( "Testing IntraPrediction::IntraPredAngleChroma\n" );
  DimensionGenerator rng;
  InputGenerator<Pel> pixels{ 10, /*is_signed=*/false };
  const int           pad = 16;

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int width  = rng.getOneOf<int>( { 2, 4, 8, 16, 32, 64 } );
    const int height = rng.getOneOf<int>( { 2, 4, 8, 16, 32 } );
    int       angle  = 0;
    while( angle % 32 == 0 )
    {
      angle = INTRA_ANG_TABLE[rng.get( 1, 31 )];
    }
    angle *= rng.get( 0, 1 ) ? -1 : 1;
    const int lowInt  = std::min( angle, angle * height ) >> 5;
    const int highInt = std::max( angle, angle * height ) >> 5;
    std::vector<Pel> border( ( highInt - lowInt ) + width + 2 + 2 * pad );
    std::generate( border.begin(), border.end(), pixels );
    if( i % 4 == 0 )
    {
      for( size_t k = 0; k < border.size(); k++ )
      {
        border[k] = ( k & 1 ) ? 1023 : 0;
      }
    }
    Pel* const       pBorder = border.data() + pad - lowInt;
    const int        stride  = width + rng.get( 0, 8 );
    std::vector<Pel> dstRef( stride * height, 0x5a5a ), dstOpt( stride * height, 0x5a5a );
    ref->IntraPredAngleChroma( dstRef.data(), stride, pBorder, width, height, angle, angle );
    opt->IntraPredAngleChroma( dstOpt.data(), stride, pBorder, width, height, angle, angle );

    std::ostringstream sstm;
    sstm << "IntraPredAngleChroma " << width << "x" << height << " angle=" << angle;
    if( !compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), stride * height ) )
    {
      return false;
    }
  }
  return true;
}

// IntraAnglePDPC for every luma block size and mode 2 .. 66 that applies it, with the parameters of initPredIntraParams
// and xPredIntraAng: wide-angle mapping, positive angles only, scale from the side (height, or width for horizontal
// modes) and the block passed transposed for horizontal modes. The reference samples after the last one the scalar code
// reads differ between the two runs (an implementation may load more, but must not use them). Bit depths 8, 10 and 12;
// random samples, and the extremes left - dst = +-max with weight 32; destination strides of the block width and of
// MAX_CU_SIZE in canary-filled buffers.
static bool check_IntraAnglePDPC( IntraPrediction* ref, IntraPrediction* opt )
{
  printf( "Testing IntraPrediction::IntraAnglePDPC for every block size and mode\n" );
  std::vector<Pel> sideRef( 1024 ), sideOpt( 1024 ), dstRef( MAX_CU_SIZE * MAX_CU_SIZE ), dstOpt( MAX_CU_SIZE * MAX_CU_SIZE );
  bool passed = true;
  for( int bd : { 8, 10, 12 } )
  for( int log2W : INTRA_LOG2_SIZES ) for( int log2H : INTRA_LOG2_SIZES )
  for( int mode = 2; mode < NUM_LUMA_MODE; mode++ )
  {
    // IntraPrediction::getWideAngle and initPredIntraParams
    static const int modeShift[] = { 0, 6, 10, 12, 14, 15 };
    const int deltaSize = std::abs( log2W - log2H );
    int predMode = mode;
    if( log2W > log2H && mode < 2 + modeShift[deltaSize] )      predMode += VDIA_IDX - 1;
    else if( log2H > log2W && mode > VDIA_IDX - modeShift[deltaSize] ) predMode -= VDIA_IDX - 1;
    const bool isModeVer = predMode >= DIA_IDX;
    const int  angMode   = isModeVer ? predMode - VER_IDX : -( predMode - HOR_IDX );
    if( angMode <= 0 )
    {
      continue;   // PDPC of angular modes needs a positive angle (pure HOR / VER use IntraHorVerPDPC)
    }
    const int inv   = INTRA_INV_ANG_TABLE[angMode];
    const int scale = std::min( 2, ( isModeVer ? log2H : log2W ) - ( floorLog2( 3 * inv - 2 ) - 8 ) );
    if( scale < 0 )
    {
      continue;
    }
    const int w = 1 << ( isModeVer ? log2W : log2H );   // as xPredIntraAng passes the block
    const int h = 1 << ( isModeVer ? log2H : log2W );
    const int n = std::min( 3 << scale, w );
    const int validSide = ( h - 1 ) + ( ( n * inv + 256 ) >> 9 ) + 2;   // samples the scalar code reads
    CHECK( validSide > ( int ) sideRef.size(), "reference buffer too small" );

    for( int kind = 0; kind < 3; kind++ )
    for( int stride : { w, ( int ) MAX_CU_SIZE } )
    {
      const int maxVal = ( 1 << bd ) - 1;
      // 0: random; 1: dst 0, left max; 2: dst max, left 0 (the largest differences, at weight 32 in column 0)
      for( int i = 0; i < validSide; i++ ) sideRef[i] = kind == 0 ? Pel( rand() & maxVal ) : kind == 1 ? Pel( maxVal ) : Pel( 0 );
      std::copy( sideRef.begin(), sideRef.begin() + validSide, sideOpt.begin() );
      for( size_t i = validSide; i < sideRef.size(); i++ )
      {
        sideRef[i] = Pel( rand() & maxVal );
        sideOpt[i] = Pel( maxVal - sideRef[i] );
      }
      std::fill( dstRef.begin(), dstRef.end(), Pel( 0x5a5a ) );
      for( int y = 0; y < h; y++ )
      for( int x = 0; x < w; x++ )
      {
        dstRef[y * stride + x] = kind == 0 ? Pel( rand() & maxVal ) : kind == 1 ? Pel( 0 ) : Pel( maxVal );
      }
      dstOpt = dstRef;
      ref->IntraAnglePDPC( dstRef.data(), stride, sideRef.data(), w, h, scale, inv );
      opt->IntraAnglePDPC( dstOpt.data(), stride, sideOpt.data(), w, h, scale, inv );
      std::ostringstream sstm;
      sstm << "IntraAnglePDPC block " << ( 1 << log2W ) << "x" << ( 1 << log2H ) << " mode=" << mode << " (" << w << "x" << h
           << " invAngle=" << inv << " scale=" << scale << ") bd=" << bd << " samples=" << kind << " stride=" << stride;
      passed = compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), static_cast<unsigned>( dstRef.size() ) ) && passed;
    }
  }
  return passed;
}

// IntraHorVerPDPC: pure horizontal / vertical modes, scale as xPredIntraAng derives it.
static bool check_IntraHorVerPDPC( IntraPrediction* ref, IntraPrediction* opt )
{
  printf( "Testing IntraPrediction::IntraHorVerPDPC\n" );
  const int stride = MAX_CU_SIZE;
  std::vector<Pel> side( 2 * MAX_CU_SIZE + 2 ), main( 2 * MAX_CU_SIZE + 2 ), dstRef( stride * MAX_CU_SIZE ), dstOpt( stride * MAX_CU_SIZE );
  bool passed = true;
  for( int bd : { 8, 10 } )
  for( int log2W : INTRA_LOG2_SIZES ) for( int log2H : INTRA_LOG2_SIZES )
  for( int kind = 0; kind < 3; kind++ )
  {
    const ClpRng clpRng{ bd };
    const int    scale = ( log2W + log2H - 2 ) >> 2;
    fillIntraSamples( side.data(), side.size(), bd, kind );
    fillIntraSamples( main.data(), main.size(), bd, ( kind + 2 ) % 3 );
    std::fill( dstRef.begin(), dstRef.end(), Pel( 0x5a5a ) );
    std::fill( dstOpt.begin(), dstOpt.end(), Pel( 0x5a5a ) );
    ref->IntraHorVerPDPC( dstRef.data(), stride, side.data(), 1 << log2W, 1 << log2H, scale, main.data(), clpRng );
    opt->IntraHorVerPDPC( dstOpt.data(), stride, side.data(), 1 << log2W, 1 << log2H, scale, main.data(), clpRng );
    std::ostringstream sstm;
    sstm << "IntraHorVerPDPC " << ( 1 << log2W ) << "x" << ( 1 << log2H ) << " bd=" << bd << " samples=" << kind;
    passed = compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), static_cast<unsigned>( dstRef.size() ) ) && passed;
  }
  return passed;
}

// Planar and the planar/DC sample filter (PDPC) on a reference buffer laid out as IntraPrediction's: the above row
// (stride 2 * width + 1) followed by the left column; widths and heights 1 .. 64 (the kernels have 1 / 2 / 4 branches),
// bit depths 8, 10 and 12, destination strides of the block width and of MAX_CU_SIZE in canary-filled buffers.
static bool check_IntraPlanarAndSampleFilter( IntraPrediction* ref, IntraPrediction* opt )
{
  printf( "Testing IntraPrediction::xPredIntraPlanar and IntraPredSampleFilter\n" );
  std::vector<Pel> refBuf( 2 * ( 2 * MAX_CU_SIZE + 1 ) ), dstRef( MAX_CU_SIZE * MAX_CU_SIZE ), dstOpt( MAX_CU_SIZE * MAX_CU_SIZE );
  bool passed = true;
  for( int bd : { 8, 10, 12 } )
  for( int log2W = 0; log2W <= 6; log2W++ ) for( int log2H = 0; log2H <= 6; log2H++ )
  for( int stride : { 1 << log2W, ( int ) MAX_CU_SIZE } )
  for( int kind = 0; kind < 3; kind++ )
  {
    const int w = 1 << log2W, h = 1 << log2H;
    const CPelBuf src( refBuf.data(), 2 * w + 1, 2 );
    fillIntraSamples( refBuf.data(), refBuf.size(), bd, kind );

    std::fill( dstRef.begin(), dstRef.end(), Pel( 0x5a5a ) );
    std::fill( dstOpt.begin(), dstOpt.end(), Pel( 0x5a5a ) );
    PelBuf predRef( dstRef.data(), stride, w, h ), predOpt( dstOpt.data(), stride, w, h );
    ref->xPredIntraPlanar( predRef, src );
    opt->xPredIntraPlanar( predOpt, src );
    std::ostringstream sstm;
    sstm << "xPredIntraPlanar " << w << "x" << h << " bd=" << bd << " samples=" << kind;
    passed = compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), static_cast<unsigned>( dstRef.size() ) ) && passed;

    if( w >= 4 && h >= 4 )   // PDPC applies from 4x4 on
    {
      fillIntraSamples( dstRef.data(), dstRef.size(), bd, ( kind + 1 ) % 3 );
      dstOpt = dstRef;
      ref->IntraPredSampleFilter( predRef, src );
      opt->IntraPredSampleFilter( predOpt, src );
      std::ostringstream sstm2;
      sstm2 << "IntraPredSampleFilter " << w << "x" << h << " bd=" << bd << " samples=" << kind;
      passed = compare_values_1d( sstm2.str(), dstRef.data(), dstOpt.data(), static_cast<unsigned>( dstRef.size() ) ) && passed;
    }
  }
  return passed;
}

// IntraPredAngleLuma for every luma mode 2 .. 66 of every block size (aspect ratios up to 16:1), with the angle,
// wide-angle mapping and width / height swap of initPredIntraParams and xPredIntraAng (fractional slopes only: integer
// slopes are copied), reference lines 0, 1 and 2 (deltaPos = angle * ( 1 + line )), negative angles reading the main
// reference to the left. Both filters, bit depths 8, 10 and 12; random samples, alternating 0 / max (drives the cubic
// filter beyond the range, so its clipping is tested) and a ramp. The reference samples outside the range the scalar
// code reads differ between the two runs; destination strides of the block width and of MAX_CU_SIZE, canary-filled.
static bool check_IntraPredAngleLumaModes( IntraPrediction* ref, IntraPrediction* opt )
{
  printf( "Testing IntraPrediction::IntraPredAngleLuma for every mode of every block size\n" );
  const int origin = 2 * MAX_CU_SIZE;   // the main reference reaches from -2 * 64 to about 2 * 64 + 4
  std::vector<Pel> refRef( 4 * MAX_CU_SIZE + 16 ), refOpt( 4 * MAX_CU_SIZE + 16 );
  std::vector<Pel> dstRef( MAX_CU_SIZE * MAX_CU_SIZE ), dstOpt( MAX_CU_SIZE * MAX_CU_SIZE );
  bool passed = true;
  for( int bd : { 8, 10 } )   // the internal bit depths VVenC codes (the NEON kernel refuses more than 10)
  for( int log2W : INTRA_LOG2_SIZES ) for( int log2H : INTRA_LOG2_SIZES )
  for( int mode = 2; mode < NUM_LUMA_MODE; mode++ )
  for( bool cubic : { true, false } )
  {
    // IntraPrediction::getWideAngle and initPredIntraParams
    static const int modeShift[] = { 0, 6, 10, 12, 14, 15 };
    const int deltaSize = std::abs( log2W - log2H );
    int predMode = mode;
    if( log2W > log2H && mode < 2 + modeShift[deltaSize] )      predMode += VDIA_IDX - 1;
    else if( log2H > log2W && mode > VDIA_IDX - modeShift[deltaSize] ) predMode -= VDIA_IDX - 1;
    const bool isModeVer = predMode >= DIA_IDX;
    const int  angMode   = isModeVer ? predMode - VER_IDX : -( predMode - HOR_IDX );
    const int  angle     = ( angMode < 0 ? -1 : 1 ) * INTRA_ANG_TABLE[std::abs( angMode )];
    if( ( std::abs( angle ) & 31 ) == 0 )
    {
      continue;   // pure horizontal / vertical or an integer slope: no interpolation
    }
    const int w = 1 << ( isModeVer ? log2W : log2H );   // xPredIntraAng predicts horizontal modes transposed
    const int h = 1 << ( isModeVer ? log2H : log2W );

    for( int line = 0; line < 3; line++ )
    for( int stride : { w, ( int ) MAX_CU_SIZE } )
    {
      const int deltaPos = angle * ( 1 + line );
      // the scalar code reads refMain[( deltaPos_y >> 5 ) + x + k], x < w, k < 4, for the rows' deltaPos_y
      const int first = std::min( deltaPos >> 5, ( deltaPos + ( h - 1 ) * angle ) >> 5 );
      const int last  = std::max( deltaPos >> 5, ( deltaPos + ( h - 1 ) * angle ) >> 5 ) + w + 2;
      CHECK( origin + first < 0 || origin + last >= ( int ) refRef.size(), "reference buffer too small" );

      const int kind = ( log2W + mode + line ) % 3;   // 0: random, 1: alternating 0 / max, 2: ramp
      const int maxVal = ( 1 << bd ) - 1;
      for( size_t i = 0; i < refRef.size(); i++ )
      {
        const int idx = int( i ) - origin;
        if( idx >= first && idx <= last )
        {
          refRef[i] = refOpt[i] = kind == 0 ? Pel( rand() & maxVal ) : kind == 1 ? Pel( ( i & 1 ) ? maxVal : 0 )
                                                                       : Pel( std::min<int>( maxVal, int( i * 7 % ( maxVal + 1 ) ) ) );
        }
        else
        {
          refRef[i] = Pel( rand() & maxVal );
          refOpt[i] = Pel( maxVal - refRef[i] );
        }
      }

      const ClpRng clpRng{ bd };
      std::fill( dstRef.begin(), dstRef.end(), Pel( 0x5a5a ) );
      std::fill( dstOpt.begin(), dstOpt.end(), Pel( 0x5a5a ) );
      ref->IntraPredAngleLuma( dstRef.data(), stride, refRef.data() + origin, w, h, deltaPos, angle, nullptr, cubic, clpRng );
      opt->IntraPredAngleLuma( dstOpt.data(), stride, refOpt.data() + origin, w, h, deltaPos, angle, nullptr, cubic, clpRng );
      std::ostringstream sstm;
      sstm << "IntraPredAngleLuma " << w << "x" << h << " mode=" << mode << " angle=" << angle << " line=" << line
           << " cubic=" << cubic << " bd=" << bd << " samples=" << kind << " stride=" << stride;
      passed = compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), static_cast<unsigned>( dstRef.size() ) ) && passed;
    }
  }
  return passed;
}

// IntraPredAngleLumaHor (horizontal luma modes in the block's own orientation) against the reference implementation's
// IntraPredAngleLuma on the transposed block, its IntraAnglePDPC (positive angles, reference line 0) and a transpose:
// every block width 8..64 and height 4..64 (aspect ratios up to 16:1), every horizontal mode after the wide-angle
// mapping with a fractional |angle| <= 29, reference lines 0, 1 and 2, both filters, bit depths 8 and 10. Samples:
// random, alternating 0 / max (the cubic clip), a ramp, and the PDPC extremes (prediction 0 with side samples at max,
// and the reverse). Main and side samples outside the ranges the scalar code reads differ between the two runs;
// destination strides of the block width and of MAX_CU_SIZE in canary-filled buffers, compared whole.
static bool check_IntraPredAngleLumaHor( IntraPrediction* ref, IntraPrediction* opt )
{
  if( !opt->IntraPredAngleLumaHor )
  {
    return true;   // no such kernel for this target
  }
  printf( "Testing IntraPrediction::IntraPredAngleLumaHor for every horizontal mode of every block size\n" );
  const int origin = 2 * MAX_CU_SIZE;
  std::vector<Pel> mainRef( 4 * MAX_CU_SIZE + 16 ), mainOpt( 4 * MAX_CU_SIZE + 16 ), sideRef( 1024 ), sideOpt( 1024 );
  std::vector<Pel> tmp( MAX_CU_SIZE * MAX_CU_SIZE ), dstRef( MAX_CU_SIZE * MAX_CU_SIZE ), dstOpt( MAX_CU_SIZE * MAX_CU_SIZE );
  const unsigned size = static_cast<unsigned>( dstRef.size() );
  bool passed = true;
  for( int bd : { 8, 10 } )   // the internal bit depths VVenC codes (the NEON kernel refuses more than 10)
  for( int log2W : INTRA_LOG2_SIZES ) for( int log2H : INTRA_LOG2_SIZES )
  for( int mode = 2; mode < NUM_LUMA_MODE; mode++ )
  for( bool cubic : { true, false } )
  {
    const int w = 1 << log2W, h = 1 << log2H;   // the block
    if( w < 8 )
    {
      continue;
    }
    // IntraPrediction::getWideAngle and initPredIntraParams
    static const int modeShift[] = { 0, 6, 10, 12, 14, 15 };
    const int deltaSize = std::abs( log2W - log2H );
    int predMode = mode;
    if( log2W > log2H && mode < 2 + modeShift[deltaSize] )      predMode += VDIA_IDX - 1;
    else if( log2H > log2W && mode > VDIA_IDX - modeShift[deltaSize] ) predMode -= VDIA_IDX - 1;
    if( predMode >= DIA_IDX )
    {
      continue;   // vertical
    }
    const int angMode = -( predMode - HOR_IDX );
    const int angle   = ( angMode < 0 ? -1 : 1 ) * INTRA_ANG_TABLE[std::abs( angMode )];
    if( ( std::abs( angle ) & 31 ) == 0 || std::abs( angle ) > 29 )
    {
      continue;   // pure horizontal, an integer slope or a steep wide angle: the transposed path
    }
    const int inv   = INTRA_INV_ANG_TABLE[std::abs( angMode )];
    const int scale = std::min( 2, log2W - ( floorLog2( 3 * inv - 2 ) - 8 ) );

    for( int line = 0; line < 3; line++ )
    for( int stride : { w, ( int ) MAX_CU_SIZE } )
    {
      const bool pdpc     = angMode > 0 && scale >= 0 && line == 0;
      const int  deltaPos = angle * ( 1 + line );
      // the scalar code reads refMain[i_x + y + k], i_x = ( deltaPos + x * angle ) >> 5, x < w, y < h, k < 4
      const int first = std::min( deltaPos >> 5, ( deltaPos + ( w - 1 ) * angle ) >> 5 );
      const int last  = std::max( deltaPos >> 5, ( deltaPos + ( w - 1 ) * angle ) >> 5 ) + h + 2;
      const int n     = pdpc ? std::min( 3 << scale, h ) : 0;
      const int validSide = pdpc ? w + ( ( n * inv + 256 ) >> 9 ) + 1 : 0;   // refSide[x + off( y ) + 1], y < n
      CHECK( origin + first < 0 || origin + last >= ( int ) mainRef.size() || validSide > ( int ) sideRef.size(), "reference buffer too small" );

      const int kind   = ( log2W + log2H + mode + line ) % 5;   // 0 random, 1 alternating 0 / max, 2 ramp, 3 / 4 PDPC extremes
      const int maxVal = ( 1 << bd ) - 1;
      for( int i = 0; i < ( int ) mainRef.size(); i++ )
      {
        const int idx = i - origin;
        if( idx >= first && idx <= last )
        {
          mainRef[i] = mainOpt[i] = kind == 0 ? Pel( rand() & maxVal ) : kind == 1 ? Pel( ( i & 1 ) ? maxVal : 0 )
                                  : kind == 2 ? Pel( std::min( maxVal, i * 7 % ( maxVal + 1 ) ) ) : kind == 3 ? Pel( 0 ) : Pel( maxVal );
        }
        else
        {
          mainRef[i] = Pel( rand() & maxVal );
          mainOpt[i] = Pel( maxVal - mainRef[i] );
        }
      }
      for( int i = 0; i < ( int ) sideRef.size(); i++ )
      {
        const Pel v = kind == 3 ? Pel( maxVal ) : kind == 4 ? Pel( 0 ) : Pel( rand() & maxVal );
        sideRef[i]  = i < validSide ? v : Pel( rand() & maxVal );
        sideOpt[i]  = i < validSide ? sideRef[i] : Pel( maxVal - sideRef[i] );
      }

      const ClpRng clpRng{ bd };
      std::fill( tmp.begin(), tmp.end(), Pel( 0x5a5a ) );
      std::fill( dstRef.begin(), dstRef.end(), Pel( 0x5a5a ) );
      std::fill( dstOpt.begin(), dstOpt.end(), Pel( 0x5a5a ) );
      ref->IntraPredAngleLuma( tmp.data(), MAX_CU_SIZE, mainRef.data() + origin, h, w, deltaPos, angle, nullptr, cubic, clpRng );
      if( pdpc )
      {
        ref->IntraAnglePDPC( tmp.data(), MAX_CU_SIZE, sideRef.data(), h, w, scale, inv );
      }
      for( int y = 0; y < h; y++ ) for( int x = 0; x < w; x++ ) dstRef[y * stride + x] = tmp[x * MAX_CU_SIZE + y];
      opt->IntraPredAngleLumaHor( dstOpt.data(), stride, mainOpt.data() + origin, sideOpt.data(), w, h, angle, line, pdpc ? scale : 0, inv, cubic, pdpc, clpRng );
      std::ostringstream sstm;
      sstm << "IntraPredAngleLumaHor " << w << "x" << h << " mode=" << mode << " angle=" << angle << " line=" << line << " cubic=" << cubic
           << " pdpc=" << pdpc << " scale=" << scale << " bd=" << bd << " samples=" << kind << " stride=" << stride;
      passed = compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), size ) && passed;
    }
  }
  return passed;
}

static bool test_IntraPred()
{
  IntraPrediction ref{ /*enableOpt=*/false };
  IntraPrediction opt{ /*enableOpt=*/true };

  unsigned num_cases = NUM_CASES;
  bool passed        = true;

  passed = check_IntraPredAngleLuma( &ref, &opt, num_cases ) && passed;
  passed = check_LMLumaDownsample420( &ref, &opt, num_cases ) && passed;
  passed = check_LMLumaDownsampleCollocated420( ref, opt ) && passed;
  passed = check_IntraFilterRefSamples( &ref, &opt, num_cases ) && passed;
  passed = check_IntraPredAngleChroma( &ref, &opt, num_cases ) && passed;
  passed = check_IntraAnglePDPC( &ref, &opt ) && passed;
  passed = check_IntraHorVerPDPC( &ref, &opt ) && passed;
  passed = check_IntraPlanarAndSampleFilter( &ref, &opt ) && passed;
  passed = check_IntraPredAngleLumaModes( &ref, &opt ) && passed;
  passed = check_IntraPredAngleLumaHor( &ref, &opt ) && passed;

  return passed;
}
#endif // ENABLE_SIMD_OPT_INTRAPRED

#if ENABLE_SIMD_TRAFO
static bool check_cpyCoeff( TCoeffOps* ref, TCoeffOps* opt, unsigned num_cases )
{
  DimensionGenerator dim;

  static constexpr size_t buf_size = MAX_CU_SIZE * MAX_CU_SIZE;

  // Use xMalloc to create aligned buffers for x86.
  Pel    *src     = ( Pel*    )xMalloc( Pel,    buf_size );
  TCoeff *dst_ref = ( TCoeff* )xMalloc( TCoeff, buf_size );
  TCoeff *dst_opt = ( TCoeff* )xMalloc( TCoeff, buf_size );

  bool passed = true;

  // This function copies the prediction residue, which is signed 11-bit.
  InputGenerator<Pel> inp_gen{ 11, /*is_signed=*/true };

  std::ostringstream sstm_test;
  sstm_test << "TCoeffOps::cpyCoeff";
  std::cout << "Testing " << sstm_test.str() << std::endl;

  for( unsigned n = 0; n < num_cases; n++ )
  {
    // Set height and width to powers of two: 4 to 128 (MAX_CU_SIZE).
    unsigned log2height = dim.get( 2, 7 );
    unsigned log2width = dim.get( 2, 7 );
    unsigned height = 1 << log2height;
    unsigned width = 1 << log2width;
    ptrdiff_t srcStride = dim.get( width, MAX_CU_SIZE );

    // Fill input buffers with signed data.
    std::generate( src, src + buf_size, inp_gen );

    // Clear output blocks.
    memset( dst_ref, 0, buf_size * sizeof( TCoeff ) );
    memset( dst_opt, 0, buf_size * sizeof( TCoeff ) );

    std::ostringstream sstm_subtest;

    if( width % 8 == 0 )
    {
      ref->cpyCoeff8( src, srcStride, dst_ref, width, height );
      opt->cpyCoeff8( src, srcStride, dst_opt, width, height );

      sstm_subtest << sstm_test.str() << "8";
    }
    else if( width % 4 == 0 )
    {
      ref->cpyCoeff4( src, srcStride, dst_ref, width, height );
      opt->cpyCoeff4( src, srcStride, dst_opt, width, height );

      sstm_subtest << sstm_test.str() << "4";
    }
    else // Shouldn't come here.
    {
      THROW( "Unsupported size" );
    }

    sstm_subtest << " srcStride=" << srcStride << " w=" << width << " h=" << height;

    passed = compare_values_2d( sstm_subtest.str(), dst_ref, dst_opt, height, width ) && passed;
  }

  xFree( src );
  xFree( dst_ref );
  xFree( dst_opt );

  return passed;
}

// The residual copies of the inverse transforms and of transform skip: the coefficients are within 16 bit, where the
// saturating SIMD versions equal the C cast. The destination is compared including the columns beyond the block.
static bool check_cpyResi( TCoeffOps* ref, TCoeffOps* opt, unsigned num_cases )
{
  DimensionGenerator dim;

  static constexpr size_t buf_size = MAX_CU_SIZE * MAX_CU_SIZE;

  // Use xMalloc to create aligned buffers for x86.
  TCoeff *src     = ( TCoeff* )xMalloc( TCoeff, buf_size );
  Pel    *dst_ref = ( Pel*    )xMalloc( Pel,    buf_size );
  Pel    *dst_opt = ( Pel*    )xMalloc( Pel,    buf_size );

  bool passed = true;

  // any 16-bit value (RAND_MAX may be only 2^15 - 1)
  auto inp_gen = []() { return TCoeff( Pel( ( rand() << 8 ) ^ rand() ) ); };

  std::ostringstream sstm_test;
  sstm_test << "TCoeffOps::cpyResi";
  std::cout << "Testing " << sstm_test.str() << std::endl;

  for( unsigned n = 0; n < num_cases; n++ )
  {
    // Set height and width to powers of two: 4 to 128 (MAX_CU_SIZE).
    unsigned height = 1 << dim.get( 2, 7 );
    unsigned width = 1 << dim.get( 2, 7 );
    const unsigned dstStride = dim.get( width, MAX_CU_SIZE );

    std::generate( src, src + buf_size, inp_gen );
    std::fill( dst_ref, dst_ref + buf_size, Pel( 0x5a5a ) );
    std::fill( dst_opt, dst_opt + buf_size, Pel( 0x5a5a ) );

    std::ostringstream sstm_subtest;

    if( width % 8 == 0 )
    {
      ref->cpyResi8( src, dst_ref, dstStride, width, height );
      opt->cpyResi8( src, dst_opt, dstStride, width, height );

      sstm_subtest << sstm_test.str() << "8";
    }
    else
    {
      ref->cpyResi4( src, dst_ref, dstStride, width, height );
      opt->cpyResi4( src, dst_opt, dstStride, width, height );

      sstm_subtest << sstm_test.str() << "4";
    }

    sstm_subtest << " dstStride=" << dstStride << " w=" << width << " h=" << height;

    passed = compare_values_2d( sstm_subtest.str(), dst_ref, dst_opt, height, dstStride ) && passed;
  }

  xFree( src );
  xFree( dst_ref );
  xFree( dst_opt );

  return passed;
}

static bool check_roundClip8( TCoeffOps* ref, TCoeffOps* opt, unsigned num_cases, unsigned width, unsigned height )
{
  static constexpr size_t buf_size = MAX_CU_SIZE * MAX_CU_SIZE;

  // Use xMalloc to create aligned buffers for x86.
  TCoeff *dst_ref = ( TCoeff* )xMalloc( TCoeff, buf_size );
  TCoeff *dst_opt = ( TCoeff* )xMalloc( TCoeff, buf_size );

  bool passed = true;

  // Use input values up to signed 22-bit based from a real encode.
  static constexpr unsigned input_bd = 22;
  InputGenerator<TCoeff> inp_gen{ input_bd, /*is_signed=*/true };

  // Stride is same as width.
  unsigned stride = width;

  // Set min/max clip to signed 16-bit.
  const TCoeff outputMin = INT16_MIN;
  const TCoeff outputMax = INT16_MAX;

  std::ostringstream sstm_test;
  sstm_test << "TCoeffOps::roundClip8 w=" << width << " h=" << height << " stride=" << stride;
  std::cout << "Testing " << sstm_test.str() << std::endl;

  for( unsigned output_bd : { 8, 10 } )
  {
    const TCoeff shift = input_bd - ( output_bd + 1 );
    const TCoeff round = 1 << ( shift - 1 );

    std::ostringstream sstm_subtest;
    sstm_subtest << sstm_test.str() << " round=" << round << " shift=" << shift << " bitDepth=" << output_bd;

    for( unsigned n = 0; n < num_cases; n++ )
    {
      // Fill input buffers with signed data.
      std::generate( dst_ref, dst_ref + buf_size, inp_gen );
      std::memcpy( dst_opt, dst_ref, buf_size * sizeof( TCoeff ) );

      ref->roundClip8( dst_ref, width, height, stride, outputMin, outputMax, round, shift );
      opt->roundClip8( dst_opt, width, height, stride, outputMin, outputMax, round, shift );

      passed = compare_values_2d( sstm_subtest.str(), dst_ref, dst_opt, height, stride ) && passed;
    }
  }

  xFree( dst_ref );
  xFree( dst_opt );

  return passed;
}

template<typename G, typename T>
static bool check_one_fastInvCore( TCoeffOps* ref, TCoeffOps* opt, unsigned idx, unsigned trSize, unsigned lines,
                                   unsigned reducedLines, unsigned rows, TCoeff shift, G input_generator, T trafo_generator )
{
  CHECK( lines == 0, "Lines must be non-zero" );
  CHECK( reducedLines > lines, "ReducedLines must be less than or equal to lines" );
  CHECK( rows == 0, "Rows must be non-zero" );
  CHECK( rows % 4, "Rows must be a multiple of four" );
  CHECK( rows > trSize, "Rows must not be larger than transformation size" );

  std::ostringstream sstm;
  sstm << "fastInvCore trSize=" << trSize << " lines=" << lines << " reducedLines=" << reducedLines << " rows=" << rows
       << " shift=" << shift;

  TMatrixCoeff *it   = ( TMatrixCoeff* ) xMalloc( TMatrixCoeff, trSize * trSize );
  TCoeff       *src  = ( TCoeff* )       xMalloc( TCoeff,       trSize * lines );
  TCoeff       *dst0 = ( TCoeff* )       xMalloc( TCoeff,       trSize * lines );
  TCoeff       *dst1 = ( TCoeff* )       xMalloc( TCoeff,       trSize * lines );

  // First `rows` of coefficients are non-zero, remainder are zero.
  std::generate_n( it, rows * trSize, trafo_generator );
  std::fill_n( it + rows * trSize, (trSize - rows) * trSize, 0 );

  // Initialize source and destination buffers.
  std::generate_n( src, trSize * lines, input_generator );
  std::generate_n( dst0, trSize * lines, input_generator );  // Kernels set dst themselves.
  std::copy_n( dst0, trSize * lines, dst1 );

  // The clip range of the callers.
  const TCoeff outputMin = INT16_MIN;
  const TCoeff outputMax = INT16_MAX;
  const TCoeff round     = 1 << ( shift - 1 );

  ref->fastInvCore[ idx ]( it, src, dst0, lines, reducedLines, rows, outputMin, outputMax, round, shift );
  opt->fastInvCore[ idx ]( it, src, dst1, lines, reducedLines, rows, outputMin, outputMax, round, shift );

  auto ret = compare_values_2d( sstm.str(), dst0, dst1, trSize, lines );

  xFree( it );
  xFree( src );
  xFree( dst0 );
  xFree( dst1 );

  return ret;
}

template<typename G, typename T>
static bool check_one_fastFwdCore_2D( TCoeffOps* ref, TCoeffOps* opt, unsigned idx, unsigned trSize, unsigned line,
                                      unsigned reducedLine, unsigned cutoff, unsigned shift, G input_generator, T trafo_generator )
{
  CHECK( line == 0, "Line must be non-zero" );
  CHECK( reducedLine > line, "ReducedLine must be less than or equal to line" );
  CHECK( cutoff == 0, "Cutoff must be non-zero" );
  CHECK( cutoff % 4, "Cutoff must be a multiple of four" );
  CHECK( cutoff > trSize, "Cutoff must not be larger than transformation size" );
  CHECK( shift == 0, "Shift must be at least one" );

  std::ostringstream sstm;
  sstm << "fastFwdCore_2D trSize=" << trSize << " line=" << line << " reducedLine=" << reducedLine
       << " cutoff=" << cutoff << " shift=" << shift;

  TMatrixCoeff *tc   = ( TMatrixCoeff* ) xMalloc( TMatrixCoeff, trSize * trSize );
  TCoeff       *src  = ( TCoeff* )       xMalloc( TCoeff,       trSize * line );
  TCoeff       *dst0 = ( TCoeff* )       xMalloc( TCoeff,       trSize * line );
  TCoeff       *dst1 = ( TCoeff* )       xMalloc( TCoeff,       trSize * line );

  // Initialize source and destination buffers, make sure that destination
  // buffers match in elements that are not written to by the kernel being
  // tested.
  std::generate( tc,  tc + trSize * trSize, trafo_generator );
  std::generate( src, src + trSize * line,  input_generator );
  memset( dst0, 0, trSize * line * sizeof( TCoeff ) );
  memset( dst1, 0, trSize * line * sizeof( TCoeff ) );

  ref->fastFwdCore_2D[ idx ]( tc, src, dst0, line, reducedLine, cutoff, shift );
  opt->fastFwdCore_2D[ idx ]( tc, src, dst1, line, reducedLine, cutoff, shift );

  // Don't check for over-writes past reducedLine columns here, since the
  // existing x86 implementations would fail.
  auto ret = compare_values_2d( sstm.str(), dst0, dst1, trSize, reducedLine, line );

  xFree( tc );
  xFree( src );
  xFree( dst0 );
  xFree( dst1 );

  return ret;
}

static bool check_fastInvCore( TCoeffOps* ref, TCoeffOps* opt, unsigned num_cases, unsigned idx, unsigned trSize )
{
  printf( "Testing TCoeffOps::fastInvCore trSize=%d\n", trSize );
  InputGenerator<TCoeff> g{ 16 };
  TrafoGenerator<TMatrixCoeff> t{ 8 };
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    // reducedLines as the callers pass it: all lines when they are fewer than 4, else a multiple of four (the x86
    // kernels write whole groups of 4 lines).
    unsigned lines        = 1 << rng.get( 0, 6 );
    unsigned reducedLines = lines <= 2 ? lines : std::min( 32u, rng.get( 4, lines, 4 ) );
    unsigned rows         = rng.get( 4, trSize, 4 );  // Cutoff must be a non-zero multiple of four.
    // The first stage's shift: most sums clip, at both ends. A second stage's: few do.
    TCoeff   shift        = i & 1 ? 12 : 7;
    if( !check_one_fastInvCore( ref, opt, idx, trSize, lines, reducedLines, rows, shift, g, t ) )
    {
      return false;
    }
  }

  return true;
}

// TCoeffOps::fastInvDCT2[3..5] (the whole inverse DCT-II 16/32/64 including the zeroed skip lines) against the matrix
// multiply fastInverseDCT2_MM, at the shifts of the callers (7 for the first stage, 20 - bitDepth for the second). The
// inputs stay within the bound that keeps every output in the int16 range, where roundClip8's clip has no effect (the
// NEON roundClip8 does not clip): random values and the bound's extremes; every line / reducedLine / cutoff
// combination the callers use.
static bool check_fastInvDCT2( TCoeffOps* ref, TCoeffOps* opt, unsigned idx, unsigned trSize )
{
  printf( "Testing TCoeffOps::fastInvDCT2 trSize=%d\n", trSize );
  DimensionGenerator rng;

  const unsigned size = trSize * 64;
  TCoeff* src  = ( TCoeff* ) xMalloc( TCoeff, size );
  TCoeff* dst0 = ( TCoeff* ) xMalloc( TCoeff, size + 16 );
  TCoeff* dst1 = ( TCoeff* ) xMalloc( TCoeff, size + 16 );
  bool passed  = true;

  for( unsigned line : { 1, 2, 4, 8, 16, 32, 64 } )
  {
    for( unsigned reducedLine = line <= 2 ? line : 4; reducedLine <= line; reducedLine += line <= 2 ? line : 4 )
    {
      for( unsigned cutoff = 4; cutoff <= std::min( trSize, 32u ); cutoff += 4 )
      {
        for( int shift : { 7, 8, 10, 12 } )
        {
          // |sum| <= cutoff * 90 * maxAbs, so that ( sum + round ) >> shift fits int16
          const int maxAbs = int( std::min<int64_t>( 32767, ( int64_t( 32767 ) << shift ) / ( cutoff * 90 ) ) );
          for( int dist = 0; dist < 2; dist++ )
          {
            for( unsigned n = 0; n < size; n++ )
            {
              src[n] = dist == 0 ? int( rng.get( 0, 2 * maxAbs ) ) - maxAbs : ( rng.get( 0, 1 ) ? maxAbs : -maxAbs );
            }
            std::fill( dst0, dst0 + size + 16, 0x5a5a5a5a );
            std::fill( dst1, dst1 + size + 16, 0x5a5a5a5a );

            ref->fastInvDCT2[idx]( src, dst0, shift, line, line - reducedLine, trSize - cutoff, INT16_MIN, INT16_MAX );
            opt->fastInvDCT2[idx]( src, dst1, shift, line, line - reducedLine, trSize - cutoff, INT16_MIN, INT16_MAX );

            std::ostringstream sstm;
            sstm << "fastInvDCT2 trSize=" << trSize << " line=" << line << " reducedLine=" << reducedLine << " cutoff=" << cutoff
                 << " shift=" << shift << " inputs=" << dist;
            passed = compare_values_1d( sstm.str(), dst0, dst1, size + 16 ) && passed;   // stray writes fail too
          }
        }
      }
    }
  }

  xFree( src );
  xFree( dst0 );
  xFree( dst1 );

  return passed;
}

static bool check_fastFwdCore_2D( TCoeffOps* ref, TCoeffOps* opt, unsigned num_cases, unsigned idx, unsigned trSize )
{
  printf( "Testing TCoeffOps::fastFwdCore_2D trSize=%d\n", trSize );
  InputGenerator<TCoeff> g{ 11 }; // signed 10 bit in both positive/negative, i.e. 11 bit shifted to signed
  TrafoGenerator<TMatrixCoeff> t{ 8 };
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    // Clamp line down to the next multiple of four when generating reducedLine
    // to avoid existing x86 implementations over-writing.
    unsigned line        = 1 << rng.get( 1, 6 );
    unsigned reducedLine = line == 2 ? 2 : std::min( 32u, rng.get( 4, line, 4 ) );
    unsigned cutoff      = rng.get( 4, trSize, 4 );  // Cutoff must be a non-zero multiple of four.
    unsigned shift       = rng.get( 1, 16 );          // Shift must be at least one to avoid UB.
    if( !check_one_fastFwdCore_2D( ref, opt, idx, trSize, line, reducedLine, cutoff, shift, g, t ) )
    {
      return false;
    }
  }

  return true;
}

// The forward cores with the encoder's real matrices (DCT-II, DST-7, DCT-8) and with random 8-bit matrices, on inputs
// at the int16 extremes (the SIMD kernels saturate to int16, the scalar core does not, so larger inputs would differ),
// for every line / reducedLine / cutoff combination the x86 kernels accept, including reducedLine 2 and cutoff 4 and 8.
static bool check_fastFwdCore_2D_extreme( TCoeffOps* ref, TCoeffOps* opt, unsigned idx, unsigned trSize )
{
  printf( "Testing TCoeffOps::fastFwdCore_2D extreme inputs, real matrices trSize=%d\n", trSize );
  std::vector<const TMatrixCoeff*> matrices;
  switch( trSize )
  {
  case  4: matrices = { g_trCoreDCT2P4 [TRANSFORM_FORWARD][0], g_trCoreDST7P4 [TRANSFORM_FORWARD][0], g_trCoreDCT8P4 [TRANSFORM_FORWARD][0] }; break;
  case  8: matrices = { g_trCoreDCT2P8 [TRANSFORM_FORWARD][0], g_trCoreDST7P8 [TRANSFORM_FORWARD][0], g_trCoreDCT8P8 [TRANSFORM_FORWARD][0] }; break;
  case 16: matrices = { g_trCoreDCT2P16[TRANSFORM_FORWARD][0], g_trCoreDST7P16[TRANSFORM_FORWARD][0], g_trCoreDCT8P16[TRANSFORM_FORWARD][0] }; break;
  case 32: matrices = { g_trCoreDCT2P32[TRANSFORM_FORWARD][0], g_trCoreDST7P32[TRANSFORM_FORWARD][0], g_trCoreDCT8P32[TRANSFORM_FORWARD][0] }; break;
  case 64: matrices = { g_trCoreDCT2P64[TRANSFORM_FORWARD][0] }; break;
  }
  matrices.push_back( nullptr );   // random 8-bit matrix

  // int16 extremes and zero, with some random 16-bit values in between
  auto extreme = []() -> TCoeff
  {
    switch( rand() % 4 )
    {
    case 0:  return  32767;
    case 1:  return -32768;
    case 2:  return  0;
    default: return TCoeff( Pel( ( rand() << 8 ) ^ rand() ) );   // any int16 value (RAND_MAX may be only 2^15 - 1)
    }
  };
  TrafoGenerator<TMatrixCoeff> random8bit{ 8 };
  DimensionGenerator rng;

  for( const TMatrixCoeff* matrix : matrices )
  {
    for( unsigned line : { 2, 4, 8, 16, 32, 64 } )
    {
      for( unsigned reducedLine = line == 2 ? 2 : 4; reducedLine <= std::min( line, 32u ); reducedLine += line == 2 ? 2 : 4 )
      {
        for( unsigned cutoff = 4; cutoff <= trSize; cutoff += 4 )
        {
          const unsigned shift = rng.get( 1, 16 );
          auto trafo = [matrix, &random8bit, k = 0u]() mutable { return matrix ? matrix[k++] : random8bit(); };
          if( !check_one_fastFwdCore_2D( ref, opt, idx, trSize, line, reducedLine, cutoff, shift, extreme, trafo ) )
          {
            return false;
          }
        }
      }
    }
  }

  return true;
}

// The even/odd split of the SIMD forward DCT-II relies on the matrix symmetry T[j][N - 1 - k] = (-1)^j * T[j][k]; the
// even rows of the N-point matrix are the N/2-point matrix (nesting).
static bool check_dct2_matrix_symmetry()
{
  printf( "Testing forward DCT-II matrices: symmetry and nesting\n" );
  const TMatrixCoeff* matrices[] = { g_trCoreDCT2P4[TRANSFORM_FORWARD][0], g_trCoreDCT2P8[TRANSFORM_FORWARD][0],
                                     g_trCoreDCT2P16[TRANSFORM_FORWARD][0], g_trCoreDCT2P32[TRANSFORM_FORWARD][0],
                                     g_trCoreDCT2P64[TRANSFORM_FORWARD][0] };
  for( unsigned m = 1; m < 5; m++ )
  {
    const unsigned n = 4 << m;
    const TMatrixCoeff* t    = matrices[m];
    const TMatrixCoeff* half = matrices[m - 1];
    for( unsigned j = 0; j < n; j++ )
    {
      for( unsigned k = 0; k < n / 2; k++ )
      {
        const int mirrored = ( j & 1 ) ? -t[j * n + n - 1 - k] : t[j * n + n - 1 - k];
        if( t[j * n + k] != mirrored || ( !( j & 1 ) && t[j * n + k] != half[j / 2 * ( n / 2 ) + k] ) )
        {
          printf( "failed: DCT-II %u-point matrix, row %u column %u\n", n, j, k );
          return false;
        }
      }
    }
  }
  return true;
}

// TCoeffOps::fastFwdDCT2[2..5] (the whole forward DCT-II 16/32/64 and 8 including the zeroed columns) against the
// scalar matrix multiply. Inputs: residuals, the extremes of the SIMD even/odd split's range (16383, -16384), values
// that trip its range check (16384, 32767, -32768, at one random position) and random int16; every line / reducedLine /
// cutoff combination the callers use, plus line 1 and cutoffs the split leaves to the matrix multiply (4, and 12 from
// 16 points).
static bool check_fastFwdDCT2( TCoeffOps* ref, TCoeffOps* opt, unsigned idx, unsigned trSize )
{
  printf( "Testing TCoeffOps::fastFwdDCT2 trSize=%d\n", trSize );
  const TMatrixCoeff* tc = trSize == 8  ? g_trCoreDCT2P8[TRANSFORM_FORWARD][0]
                         : trSize == 16 ? g_trCoreDCT2P16[TRANSFORM_FORWARD][0]
                         : trSize == 32 ? g_trCoreDCT2P32[TRANSFORM_FORWARD][0] : g_trCoreDCT2P64[TRANSFORM_FORWARD][0];
  const unsigned coreIdx = Log2( trSize ) - 2;   // fastFwdCore_* index of the same size
  DimensionGenerator rng;

  // aligned as the encoder's buffers (the SIMD kernels use aligned loads)
  const unsigned size = trSize * 64;
  TCoeff* src  = ( TCoeff* ) xMalloc( TCoeff, size );
  TCoeff* dst0 = ( TCoeff* ) xMalloc( TCoeff, size );
  TCoeff* dst1 = ( TCoeff* ) xMalloc( TCoeff, size );
  bool passed  = true;

  for( unsigned line : { 1, 2, 4, 8, 16, 32, 64 } )
  {
    for( unsigned reducedLine = line <= 2 ? line : 4; reducedLine <= line; reducedLine += line <= 2 ? line : 4 )
    {
      for( unsigned cutoff = 4; cutoff <= std::min( trSize, 32u ); cutoff += 4 )
      {
        for( int dist = 0; dist < 6; dist++ )
        {
          for( unsigned n = 0; n < size; n++ )
          {
            src[n] = dist == 0 ? int( rng.get( 0, 2047 ) ) - 1024
              : dist == 1 ? ( rng.get( 0, 1 ) ? 16383 : -16384 )
              : dist == 2 ? int( rng.get( 0, 32767 ) ) - 16384
              : dist == 3 ? TCoeff( Pel( ( rand() << 8 ) ^ rand() ) )   // any int16 value (RAND_MAX may be only 2^15 - 1)
              : dist == 4 ? ( rng.get( 0, 1 ) ? 8191 : -8192 )         // the extremes of [-8192, 8191]
              :             -8192;
          }
          if( dist == 2 )
          {
            // values the range check must catch, in a line that changes with the cut-off (m * 5 % reducedLine: with
            // reducedLine 8, lines 5, 2, 7 and 4 for the cut-offs 8, 16, 24 and 32) and, for the cut-off 24, also in the
            // line 4 further on: a group of 8 lines sees them in its second half, its first half and both
            const int      trip[]   = { 16384, 32767, -32768 };
            const unsigned m        = cutoff / 8;
            const unsigned tripLine = m * 5 % reducedLine;
            src[tripLine * trSize + rng.get( 0, trSize - 1 )] = trip[rng.get( 0, 2 )];
            if( m == 3 )
            {
              src[( tripLine + 4 ) % reducedLine * trSize + rng.get( 0, trSize - 1 )] = trip[rng.get( 0, 2 )];
            }
          }
          if( dist == 5 )
          {
            // one value just outside [-8192, 8191] anywhere among -8192s: taken as in range, -8193 would wrap EE
            src[rng.get( 0, trSize * reducedLine - 1 )] = rng.get( 0, 1 ) ? 8192 : -8193;
          }
          std::fill( dst0, dst0 + size, 0x5a5a5a5a );
          std::fill( dst1, dst1 + size, 0x5a5a5a5a );
          const int shift = rng.get( 1, 16 );

          // the reference: scalar matrix multiply, then the zeroed columns; the rows past the cut-off keep the marker
          ref->fastFwdCore_2D[coreIdx]( tc, src, dst0, line, reducedLine, cutoff, shift );
          fastForwardZeroSkipped( dst0, line, reducedLine, cutoff, line - reducedLine );
          opt->fastFwdDCT2[idx]( src, dst1, shift, line, line - reducedLine, trSize - cutoff );

          std::ostringstream sstm;
          sstm << "fastFwdDCT2 trSize=" << trSize << " line=" << line << " reducedLine=" << reducedLine << " cutoff=" << cutoff
               << " shift=" << shift << " inputs=" << dist;
          passed = compare_values_1d( sstm.str(), dst0, dst1, size ) && passed;   // the whole buffer: stray writes fail
        }
      }
    }
  }

  xFree( src );
  xFree( dst0 );
  xFree( dst1 );

  return passed;
}

static const TMatrixCoeff* trCoreMatrix( int dir, int trType, int sizeIdx )
{
  switch( trType * 10 + sizeIdx )
  {
  case  0: return g_trCoreDCT2P2 [dir][0];
  case  1: return g_trCoreDCT2P4 [dir][0];
  case  2: return g_trCoreDCT2P8 [dir][0];
  case  3: return g_trCoreDCT2P16[dir][0];
  case  4: return g_trCoreDCT2P32[dir][0];
  case  5: return g_trCoreDCT2P64[dir][0];
  case 11: return g_trCoreDCT8P4 [dir][0];
  case 12: return g_trCoreDCT8P8 [dir][0];
  case 13: return g_trCoreDCT8P16[dir][0];
  case 14: return g_trCoreDCT8P32[dir][0];
  case 21: return g_trCoreDST7P4 [dir][0];
  case 22: return g_trCoreDST7P8 [dir][0];
  case 23: return g_trCoreDST7P16[dir][0];
  case 24: return g_trCoreDST7P32[dir][0];
  default: return nullptr;
  }
}

// TCoeffOps::fastFwdPel against the matrix multiply it stands for, for all transform types and sizes and every line
// count and cutoff. The inputs reach the range the even/odd split takes. The whole destination is compared: stray
// writes fail.
static bool check_fastPelKernels( TCoeffOps* opt )
{
  printf( "Testing TCoeffOps::fastFwdPel\n" );
  DimensionGenerator rng;
  bool passed = true;

  for( int trType = 0; trType < NUM_TRANS_TYPE; trType++ )
  {
    for( int sizeIdx = 0; sizeIdx < 6; sizeIdx++ )
    {
      const int N = 2 << sizeIdx;

      for( int line : { 2, 4, 8, 16, 32, 64 } )
      {
        const int stride = N + 3;

        for( int cutoff = N <= 4 ? N : 4; cutoff <= std::min( N, 32 ); cutoff += N <= 4 ? N : 4 )
        {
          for( int dist = 0; dist < 4; ++dist )
          {
            if( opt->fastFwdPel[trType][sizeIdx] )
            {
              const TMatrixCoeff* tc = trCoreMatrix( TRANSFORM_FORWARD, trType, sizeIdx );
              const int shift = rng.get( N == 2 ? 0 : 1, 16 );
              const int rnd = shift ? 1 << ( shift - 1 ) : 0;
              const bool dct2Pel32 = N == 32 && trType == DCT2;

              std::vector<Pel> src( stride * line + 8 );
              for( Pel& v : src )
              {
                if( dist == 0 )
                {
                  v = Pel( int( rng.get( 0, 4095 ) ) - 2048 );
                }
                else if( dist == 1 )
                {
                  v = Pel( rng.get( 0, 1 ) ? 16383 : -16384 );
                }
                else if( dist == 2 && dct2Pel32 )
                {
                  v = static_cast<Pel>( static_cast<int>( rng.get( 0, 62 ) ) - 31 );
                }
                else
                {
                  v = static_cast<Pel>( static_cast<int>( rng.get( 0, 255 ) ) - 128 );
                }
              }

              if( dist == 2 )
              {
                src[0] = dct2Pel32 ? -31 : -128;
                src[1] = dct2Pel32 ? 31 : 127;
              }
              else if( dist == 3 )
              {
                // Place wide values in the last rows to exercise mixed-byte and fold-limit fallbacks.
                src[( line - 1 ) * stride + N - 1] = -16384;
                src[( line - 2 ) * stride + N - 1] = 16383;
                if( dct2Pel32 )
                {
                  for( int column : { 0, 15, 16, 31 } )
                  {
                    src[( line - 1 ) * stride + column] = 8192;
                  }
                }
              }

              std::vector<TCoeff> dst0( N * line, 0x5a5a5a5a ), dst1( N * line, 0x5a5a5a5a );
              for( int i = 0; i < line; i++ )
              {
                for( int j = 0; j < cutoff; j++ )
                {
                  int sum = 0;
                  for( int k = 0; k < N; k++ )
                  {
                    sum += src[i * stride + k] * tc[j * N + k];
                  }
                  dst0[j * line + i] = ( sum + rnd ) >> shift;
                }
              }
              opt->fastFwdPel[trType][sizeIdx]( src.data(), stride, dst1.data(), shift, line, N - cutoff );

              std::ostringstream sstm;
              sstm << "fastFwdPel trType=" << trType << " N=" << N << " line=" << line << " cutoff=" << cutoff
                   << " shift=" << shift << " inputs=" << dist;
              passed = compare_values_1d( sstm.str(), dst0.data(), dst1.data(), N * line ) && passed;
            }
          }
        }
      }
    }
  }

  return passed;
}

static bool check_fastPelDct2_64FoldedRange( const TCoeffOps& ops )
{
  const auto forward = ops.fastFwdPel[DCT2][5];
  if( !forward )
  {
    return true;
  }

  constexpr int size = 64;
  constexpr int line = 4;
  constexpr int stride = size + 7;
  constexpr int guard = 8;
  constexpr Pel endpoints[][2] = { { -64, 63 }, { -16384, 16383 }, { -16384, -16384 } };
  constexpr TCoeff sentinel = 0x5a5a5a5a;
  const TMatrixCoeff* matrix = g_trCoreDCT2P64[TRANSFORM_FORWARD][0];
  std::vector<Pel> src( line * stride, 0 );
  for( int i = 0; i < line; ++i )
  {
    for( int x = 0; x < size; ++x )
    {
      src[i * stride + x] = static_cast<Pel>( ( 13 * i + 3 * x ) % 127 - 63 );
    }
  }

  bool passed = true;
  for( const auto& values : endpoints )
  {
    // Place the fold limit in the second pair, after the first pair has already written its outputs.
    src[2 * stride] = values[0];
    src[2 * stride + size - 1] = values[1];
    for( int cutoff : { 4, 8, 16, 32 } )
    {
      for( int shift : { 1, 12, 31 } )
      {
        alignas( 32 ) TCoeff expected[line * size + 2 * guard];
        alignas( 32 ) TCoeff actual[line * size + 2 * guard];
        std::fill( std::begin( expected ), std::end( expected ), sentinel );
        std::fill( std::begin( actual ), std::end( actual ), sentinel );
        for( int f = 0; f < cutoff; ++f )
        {
          for( int i = 0; i < line; ++i )
          {
            int sum = 0;
            for( int x = 0; x < size; ++x )
            {
              sum += src[i * stride + x] * matrix[f * size + x];
            }
            expected[guard + f * line + i] = ( sum + ( 1 << ( shift - 1 ) ) ) >> shift;
          }
        }
        forward( src.data(), stride, actual + guard, shift, line, size - cutoff );
        std::ostringstream label;
        label << "64-point forward Pel fold " << values[0] << "," << values[1] << " cutoff=" << cutoff
              << " shift=" << shift;
        passed = compare_values_1d( label.str(), expected, actual, line * size + 2 * guard ) && passed;
      }
    }
  }
  return passed;
}

typedef void InvTrFn( const TCoeff*, TCoeff*, int, int, int, int, const TCoeff, const TCoeff );
typedef void FwdTrFn( const TCoeff*, TCoeff*, int, int, int, int );

// Partial-butterfly 1D transforms: the whole destination (incl. the zeroed skip lines) must match; both destinations are
// prefilled with the same marker so that writes outside the block are caught as well.
template<typename G>
static bool check_one_butterfly( const std::string& name, InvTrFn* refInv, InvTrFn* optInv, FwdTrFn* refFwd, FwdTrFn* optFwd,
                                 unsigned trSize, unsigned line, unsigned skipLine, int shift, G input_generator )
{
  std::ostringstream sstm;
  sstm << name << " trSize=" << trSize << " line=" << line << " skipLine=" << skipLine << " shift=" << shift << " input=" << input_generator.input_type();

  const unsigned size  = trSize * line;
  const unsigned guard = 16;
  std::vector<TCoeff> src( size + guard );
  std::vector<TCoeff> dst0( size + guard, 0x5a5a5a5a );
  std::vector<TCoeff> dst1( size + guard, 0x5a5a5a5a );
  std::generate( src.begin(), src.end(), input_generator );

  if( refInv )
  {
    const TCoeff clipMin = -( 1 << 15 ), clipMax = ( 1 << 15 ) - 1;
    refInv( src.data(), dst0.data(), shift, line, skipLine, 0, clipMin, clipMax );
    optInv( src.data(), dst1.data(), shift, line, skipLine, 0, clipMin, clipMax );
  }
  else
  {
    refFwd( src.data(), dst0.data(), shift, line, skipLine, 0 );
    optFwd( src.data(), dst1.data(), shift, line, skipLine, 0 );
  }
  return compare_values_1d( sstm.str(), dst0.data(), dst1.data(), size + guard );
}

static bool check_butterflies( TCoeffOps* ref, TCoeffOps* opt, unsigned num_cases )
{
  printf( "Testing TCoeffOps partial butterflies (fastInvDCT2, fastFwdDCT2, fastFwdDST7_4, fastFwdDCT8_4)\n" );
  DimensionGenerator rng;
  InputGenerator<TCoeff> g16{ 16 };
  InputGenerator<TCoeff> g11{ 11 };
  MinMaxGenerator<TCoeff> gmm16{ 16 };
  MinMaxGenerator<TCoeff> gmm11{ 11 };

  // minShift: the inverse transforms and the DCT-VIII code compute 1 << ( shift - 1 ) unconditionally
  struct Kernel { const char* name; InvTrFn* refInv; InvTrFn* optInv; FwdTrFn* refFwd; FwdTrFn* optFwd; unsigned trSize; int minShift; };
  const Kernel kernels[] = {
    { "fastInvDCT2_B2", ref->fastInvDCT2[0], opt->fastInvDCT2[0], nullptr, nullptr, 2, 1 },
    { "fastInvDCT2_B4", ref->fastInvDCT2[1], opt->fastInvDCT2[1], nullptr, nullptr, 4, 1 },
    { "fastInvDCT2_B8", ref->fastInvDCT2[2], opt->fastInvDCT2[2], nullptr, nullptr, 8, 1 },
    { "fastFwdDCT2_B2", nullptr, nullptr, ref->fastFwdDCT2[0], opt->fastFwdDCT2[0], 2, 0 },
    { "fastFwdDCT2_B4", nullptr, nullptr, ref->fastFwdDCT2[1], opt->fastFwdDCT2[1], 4, 0 },
    { "fastFwdDST7_4",  nullptr, nullptr, ref->fastFwdDST7_4,  opt->fastFwdDST7_4,  4, 0 },
    { "fastFwdDCT8_4",  nullptr, nullptr, ref->fastFwdDCT8_4,  opt->fastFwdDCT8_4,  4, 1 },
  };

  for( const auto& k : kernels )
  {
    for( unsigned i = 0; i < num_cases; ++i )
    {
      const unsigned line     = 1 << rng.get( 0, 6 );
      // zero-out of the high-frequency lines: 0, or keep 4/8/16/32 lines as the encoder does
      const unsigned keep     = line <= 4 ? line : rng.getOneOf<unsigned>( { line, line, 4, 8, 16, 32 } );
      const unsigned skipLine = keep >= line ? 0 : line - keep;
      const bool     isInv    = k.refInv != nullptr;
      const int      shift    = rng.get( k.minShift, 12 );
      bool ok = isInv ? check_one_butterfly( k.name, k.refInv, k.optInv, nullptr, nullptr, k.trSize, line, skipLine, shift, g16 )
                      : check_one_butterfly( k.name, nullptr, nullptr, k.refFwd, k.optFwd, k.trSize, line, skipLine, shift, g11 );
      ok = ok && ( isInv ? check_one_butterfly( k.name, k.refInv, k.optInv, nullptr, nullptr, k.trSize, line, skipLine, shift, gmm16 )
                         : check_one_butterfly( k.name, nullptr, nullptr, k.refFwd, k.optFwd, k.trSize, line, skipLine, shift, gmm11 ) );
      if( !ok )
      {
        return false;
      }
    }
  }
  return true;
}

static bool check_fastFwdCore_1D( TCoeffOps* ref, TCoeffOps* opt, unsigned num_cases, unsigned idx, unsigned trSize )
{
  printf( "Testing TCoeffOps::fastFwdCore_1D trSize=%d\n", trSize );
  InputGenerator<TCoeff> g{ 11 };
  MinMaxGenerator<TCoeff> gmm{ 11 };
  TrafoGenerator<TMatrixCoeff> t{ 8 };
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    const unsigned cutoff = rng.get( 1, trSize );
    const unsigned shift  = rng.get( 1, 16 );
    std::vector<TMatrixCoeff> tc( trSize * trSize );
    std::vector<TCoeff> src( trSize );
    std::vector<TCoeff> dst0( trSize, 0x5a5a5a5a );
    std::vector<TCoeff> dst1( trSize, 0x5a5a5a5a );
    std::generate( tc.begin(), tc.end(), t );
    if( i & 1 )
    {
      std::generate( src.begin(), src.end(), gmm );
    }
    else
    {
      std::generate( src.begin(), src.end(), g );
    }

    ref->fastFwdCore_1D[idx]( tc.data(), src.data(), dst0.data(), 1, 1, cutoff, shift );
    opt->fastFwdCore_1D[idx]( tc.data(), src.data(), dst1.data(), 1, 1, cutoff, shift );

    std::ostringstream sstm;
    sstm << "fastFwdCore_1D trSize=" << trSize << " cutoff=" << cutoff << " shift=" << shift;
    if( !compare_values_1d( sstm.str(), dst0.data(), dst1.data(), trSize ) )
    {
      return false;
    }
  }
  return true;
}

static bool test_TCoeffOps()
{
  TCoeffOps ref;
  TCoeffOps opt;

  ref.initTCoeffOps( /*enableOpt=*/false );
  opt.initTCoeffOps( /*enableOpt=*/true );

  unsigned num_cases = NUM_CASES;
  bool passed        = true;

  passed = check_cpyCoeff( &ref, &opt, num_cases ) && passed;
  passed = check_cpyResi( &ref, &opt, num_cases ) && passed;

  for( unsigned h : { 1, 2, 4, 8, 16, 32, 64 } )
  {
    for( unsigned w : { 8, 16, 32, 64 } )
    {
      passed = check_roundClip8( &ref, &opt, num_cases, w, h ) && passed;
    }
  }

  passed = check_fastInvCore( &ref, &opt, num_cases, 0, 4 ) && passed;
  passed = check_fastInvCore( &ref, &opt, num_cases, 1, 8 ) && passed;
  passed = check_fastInvCore( &ref, &opt, num_cases, 2, 16 ) && passed;
  passed = check_fastInvCore( &ref, &opt, num_cases, 3, 32 ) && passed;
  passed = check_fastInvCore( &ref, &opt, num_cases, 4, 64 ) && passed;
  passed = check_fastInvDCT2( &ref, &opt, 3, 16 ) && passed;
  passed = check_fastInvDCT2( &ref, &opt, 4, 32 ) && passed;
  passed = check_fastInvDCT2( &ref, &opt, 5, 64 ) && passed;

  passed = check_fastFwdCore_2D( &ref, &opt, num_cases, 0, 4 ) && passed;
  passed = check_fastFwdCore_2D( &ref, &opt, num_cases, 1, 8 ) && passed;
  passed = check_fastFwdCore_2D( &ref, &opt, num_cases, 2, 16 ) && passed;
  passed = check_fastFwdCore_2D( &ref, &opt, num_cases, 3, 32 ) && passed;
  passed = check_fastFwdCore_2D( &ref, &opt, num_cases, 4, 64 ) && passed;

  passed = check_fastFwdCore_2D_extreme( &ref, &opt, 0, 4 ) && passed;
  passed = check_fastFwdCore_2D_extreme( &ref, &opt, 1, 8 ) && passed;
  passed = check_fastFwdCore_2D_extreme( &ref, &opt, 2, 16 ) && passed;
  passed = check_fastFwdCore_2D_extreme( &ref, &opt, 3, 32 ) && passed;
  passed = check_fastFwdCore_2D_extreme( &ref, &opt, 4, 64 ) && passed;

  passed = check_dct2_matrix_symmetry() && passed;
  passed = check_fastFwdDCT2( &ref, &opt, 5, 8 ) && passed;
  passed = check_fastFwdDCT2( &ref, &opt, 2, 16 ) && passed;
  passed = check_fastFwdDCT2( &ref, &opt, 3, 32 ) && passed;
  passed = check_fastFwdDCT2( &ref, &opt, 4, 64 ) && passed;
  passed = check_fastPelKernels( &opt ) && passed;
  passed = check_fastPelDct2_64FoldedRange( opt ) && passed;

  passed = check_fastFwdCore_1D( &ref, &opt, num_cases, 0, 4 ) && passed;
  passed = check_fastFwdCore_1D( &ref, &opt, num_cases, 1, 8 ) && passed;
  passed = check_fastFwdCore_1D( &ref, &opt, num_cases, 2, 16 ) && passed;
  passed = check_fastFwdCore_1D( &ref, &opt, num_cases, 3, 32 ) && passed;
  passed = check_fastFwdCore_1D( &ref, &opt, num_cases, 4, 64 ) && passed;

  passed = check_butterflies( &ref, &opt, num_cases ) && passed;
  return passed;
}
// Joint Cb-Cr residual transforms: the derived residual, the untouched other buffer and the returned distortions must
// match. The buffers are larger than the block (stride > width), so writes outside the block are caught as well.
template<typename G>
static bool check_one_ict( TrQuant& ref, TrQuant& opt, int mode, unsigned width, unsigned height, unsigned stride,
                           G input_generator )
{
  std::ostringstream sstm;
  sstm << "ICT mode=" << mode << " " << width << "x" << height << " stride=" << stride << " input=" << input_generator.input_type();

  const unsigned size = stride * height;
  std::vector<Pel> cb( size ), cr( size );
  std::generate( cb.begin(), cb.end(), input_generator );
  std::generate( cr.begin(), cr.end(), input_generator );

  // forward: Cb and Cr are the inputs, the joint residual goes to C1 (modes 1, 2) or C2 (mode 3)
  std::vector<Pel> c1Ref( size, 0x5a5a ), c2Ref( size, 0x5a5a ), c1Opt( size, 0x5a5a ), c2Opt( size, 0x5a5a );
  const PelBuf bufCb( cb.data(), stride, width, height ), bufCr( cr.data(), stride, width, height );
  PelBuf bufC1Ref( c1Ref.data(), stride, width, height ), bufC2Ref( c2Ref.data(), stride, width, height );
  PelBuf bufC1Opt( c1Opt.data(), stride, width, height ), bufC2Opt( c2Opt.data(), stride, width, height );

  const std::pair<int64_t, int64_t> distRef = ref.m_fwdICT[mode]( bufCb, bufCr, bufC1Ref, bufC2Ref );
  const std::pair<int64_t, int64_t> distOpt = opt.m_fwdICT[mode]( bufCb, bufCr, bufC1Opt, bufC2Opt );

  bool ok = compare_value( sstm.str() + " fwd dist1", distRef.first, distOpt.first )
         && compare_value( sstm.str() + " fwd dist2", distRef.second, distOpt.second )
         && compare_values_1d( sstm.str() + " fwd c1", c1Ref.data(), c1Opt.data(), size )
         && compare_values_1d( sstm.str() + " fwd c2", c2Ref.data(), c2Opt.data(), size );

  // inverse: in place, Cr is derived from Cb (modes 1, 2) or Cb from Cr (mode 3)
  std::vector<Pel> cbRef( cb ), crRef( cr ), cbOpt( cb ), crOpt( cr );
  PelBuf bufCbRef( cbRef.data(), stride, width, height ), bufCrRef( crRef.data(), stride, width, height );
  PelBuf bufCbOpt( cbOpt.data(), stride, width, height ), bufCrOpt( crOpt.data(), stride, width, height );
  ref.m_invICT[mode]( bufCbRef, bufCrRef );
  opt.m_invICT[mode]( bufCbOpt, bufCrOpt );

  return ok && compare_values_1d( sstm.str() + " inv cb", cbRef.data(), cbOpt.data(), size )
            && compare_values_1d( sstm.str() + " inv cr", crRef.data(), crOpt.data(), size );
}

static bool check_ict( TrQuant& ref, TrQuant& opt, unsigned num_cases )
{
  printf( "Testing TrQuant::m_fwdICT and m_invICT\n" );
  DimensionGenerator rng;
  InputGenerator<Pel> residual{ 12 };    // 11-bit residuals as with 10-bit video, signed
  MinMaxGenerator<Pel> extremes{ 16 };   // the whole Pel range

  for( int mode = -3; mode <= 3; mode++ )
  {
    for( unsigned i = 0; i < num_cases; i++ )
    {
      const unsigned width  = 1 << rng.get( 1, 5 );
      const unsigned height = 1 << rng.get( 1, 5 );
      const unsigned stride = width + rng.get( 0, 8 );
      if( !check_one_ict( ref, opt, mode, width, height, stride, residual )
       || !check_one_ict( ref, opt, mode, width, height, stride, extremes ) )
      {
        return false;
      }
    }
  }
  return true;
}

// LFNST kernels against the scalar code, for every matrix (4x4 and 8x8, 4 sets, 2 indices) and both zero-out sizes.
// Inputs: random int16, the int16 extremes, the extremes signed like one matrix row (the largest sums the matrices
// allow), and for the forward kernel random 19-bit values and random int16 with one value just outside int16 at any
// position (both take the 32-bit path of the SIMD code). The inverse takes dequantized coefficients, which are clipped
// to int16. The whole 48-entry output is compared, so writes past the kernel's output are caught as well.
static bool check_lfnst( TrQuant& ref, TrQuant& opt, unsigned num_cases )
{
  printf( "Testing TrQuant::m_fwdLfnstNxN and m_invLfnstNxN\n" );
  // rand() may give only 15 bits (RAND_MAX 32767 on Windows): two calls for each value
  auto randBits = []( int bits ) { return ( int ) ( ( ( ( unsigned ) rand() << 15 ) ^ ( unsigned ) rand() ) & ( ( 1u << bits ) - 1 ) ) - ( 1 << ( bits - 1 ) ); };
  auto rand16   = [&]() { return randBits( 16 ); };
  auto rand19   = [&]() { return randBits( 19 ); };
  MinMaxGenerator<TCoeff> extremes{ 16 };

  for( int fwd = 0; fwd < 2; fwd++ )
  {
    for( uint32_t size = 4; size <= 8; size += 4 )
    {
      const int numIn = fwd ? ( size > 4 ? 48 : 16 ) : 16;
      for( uint32_t mode = 0; mode < 4; mode++ )
      {
        for( uint32_t index = 0; index < 2; index++ )
        {
          for( int zeroOutSize = 8; zeroOutSize <= 16; zeroOutSize += 8 )
          {
            for( unsigned c = 0; c < num_cases; c++ )
            {
              const int kind = c % ( fwd ? 5 : 3 );
              std::vector<TCoeff> src( 48, 0 );
              for( int i = 0; i < numIn; i++ )
              {
                src[i] = kind == 0 || kind == 4 ? rand16() : kind == 1 ? extremes() : kind == 3 ? rand19() : 0;
              }
              if( kind == 4 )
              {
                src[rand() % numIn] = ( rand() & 1 ) ? 32768 : -32769;
              }
              if( kind == 2 )
              {
                // the signs of one row's coefficients: the forward row j holds the weights of output j; for the
                // inverse, output j is row j of the inverse matrix
                const int     outRows = fwd ? zeroOutSize : ( size > 4 ? 48 : 16 );
                const int     j       = rand() % outRows;
                const int8_t* row     = fwd ? ( size > 4 ? g_lfnstFwd8x8[mode][index][j] : g_lfnstFwd4x4[mode][index][j] )
                                            : ( size > 4 ? g_lfnstInv8x8[mode][index][j] : g_lfnstInv4x4[mode][index][j] );
                const bool    negate  = rand() & 1;
                for( int i = 0; i < numIn; i++ )
                {
                  src[i] = ( row[i] >= 0 ) != negate ? 32767 : -32768;
                }
              }

              std::vector<TCoeff> srcRef( src ), srcOpt( src );
              std::vector<TCoeff> dstRef( 48, 0x5a5a5a5a ), dstOpt( 48, 0x5a5a5a5a );
              ( fwd ? ref.m_fwdLfnstNxN : ref.m_invLfnstNxN )( srcRef.data(), dstRef.data(), mode, index, size, zeroOutSize );
              ( fwd ? opt.m_fwdLfnstNxN : opt.m_invLfnstNxN )( srcOpt.data(), dstOpt.data(), mode, index, size, zeroOutSize );

              std::ostringstream sstm;
              sstm << ( fwd ? "fwd" : "inv" ) << "LfnstNxN size=" << size << " mode=" << mode << " index=" << index
                   << " zeroOutSize=" << zeroOutSize << " kind=" << kind;
              if( !compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), 48 )
               || !compare_values_1d( sstm.str() + " src", srcRef.data(), srcOpt.data(), 48 ) )
              {
                return false;
              }
            }
          }
        }
      }
    }
  }
  return true;
}

static bool test_TrQuant()
{
  TrQuant ref( /*enableOpt=*/false );
  TrQuant opt( /*enableOpt=*/true );

  bool passed = check_ict( ref, opt, NUM_CASES );
  passed = check_lfnst( ref, opt, 20 ) && passed;
  return passed;
}

#endif // ENABLE_SIMD_TRAFO

#if ENABLE_SIMD_OPT_MCTF

#define VVENC_MCTF_RANGE 6
template<typename G>
static bool check_one_applyBlock( MCTF* ref, MCTF* opt, unsigned srcStride, unsigned dstStride, int w, int h,
                                  unsigned bitDepth, int numRefs, G inputGenCorrectedPics )
{
  CHECK( srcStride < w, "OrgStride must be greater than or equal to width" );
  CHECK( dstStride < w, "BufStride must be greater than or equal to width" );

  std::ostringstream sstm;
  sstm << "applyBlock srcStride=" << srcStride << " dstStride=" << dstStride << " w=" << w << " h=" << h;

  InputGenerator<int> gBD{ bitDepth, /*is_signed=*/false };
  std::vector<int> verror( 2 * VVENC_MCTF_RANGE ); // BD unsigned
  std::generate( verror.begin(), verror.end(), gBD );

  const double refStrengths[2][VVENC_MCTF_RANGE] = {
      // abs(POC offset)
      // 1       2       3       4       5       6
      { 0.84375, 0.6, 0.4286, 0.3333, 0.2727, 0.2308 }, // RA
      { 1.12500, 1.0, 0.7143, 0.5556, 0.4545, 0.3846 }  // LD
  };
  std::vector<double> refStr( 2 * VVENC_MCTF_RANGE );
  std::copy( &refStrengths[0][0], &refStrengths[0][0] + 2 * VVENC_MCTF_RANGE, refStr.begin() );

  DimensionGenerator dg;
  ChromaFormat chromaFormat = dg.get( 0, 1 ) ? VVENC_CHROMA_400 : VVENC_CHROMA_420;
  ComponentID compID = ( ComponentID )dg.get( 0, 2 ); // 0 to 2

  const CompArea blk( compID, chromaFormat, Area( 0, 0, w, h ) );
  const ClpRng clpRng{ (int)bitDepth };
  const std::array<double, 3> overallStrength = { 0.5, 0.666667, 1.5 }; // Values taken from a real encoding.
  const double weightScaling = overallStrength[dg.get( 0, 2 )] * ( isChroma( compID ) ? 0.55 : 0.4 );
  const std::array<double, 3> sigmaSqVal = { 900.0, 2275.031250, 4608.0 }; // Values taken from a real encoding.
  double sigmaSq = sigmaSqVal[dg.get( 0, 2 )];

  std::vector<const Pel*> correctedPics( 2 * VVENC_MCTF_RANGE );
  std::vector<Pel> correctedPicsBuf( numRefs * w * h + w ); // allow one line overread
  std::generate( correctedPicsBuf.begin(), correctedPicsBuf.end(), inputGenCorrectedPics );
  for( int i = 0; i < numRefs; i++ )
  {
    correctedPics[i] = correctedPicsBuf.data() + i * w * h;
  }

  std::vector<Pel> src_buf( srcStride * ( h + 2 ) );
  std::generate( src_buf.begin(), src_buf.end(), gBD );

  std::vector<Pel> dst_buf_ref( dstStride * ( h + 2 ) );
  std::vector<Pel> dst_buf_opt( dstStride * ( h + 2 ) );
  
  CPelBuf src;
  PelBuf dst_ref, dst_opt;

  // source data is always padded allowing for overreads - we just offset add one line below and above
  src.buf = src_buf.data()         + srcStride;
  dst_ref.buf = dst_buf_ref.data() + dstStride;
  dst_opt.buf = dst_buf_opt.data() + dstStride;
  src.stride = srcStride;
  dst_ref.stride = dstStride;
  dst_opt.stride = dstStride;

  ref->m_applyBlock( src, dst_ref, blk, clpRng, correctedPics.data(), numRefs, verror.data(), refStr.data(),
                     weightScaling, sigmaSq );
  opt->m_applyBlock( src, dst_opt, blk, clpRng, correctedPics.data(), numRefs, verror.data(), refStr.data(),
                     weightScaling, sigmaSq );

  // The SIMDe implementation of applyBlock may differ by one bit compared to the reference implementation.
  // Adjusted tolerance to reflect this.
  return compare_values_2d( sstm.str(), dst_ref.buf, dst_opt.buf, h, w, dstStride, 1 );
}

static bool check_applyBlock( MCTF* ref, MCTF* opt, unsigned num_cases, int w, int h )
{
  printf( "Testing MCTF::applyBlock w=%d h=%d\n", w, h );
  InputGenerator<Pel> g2 { 2, /*is_signed=*/false };
  DimensionGenerator rng;

  for( unsigned bitDepth : { 8, 10 } )
  {
    InputGenerator<Pel> gBD{ bitDepth, /*is_signed=*/false };
    for( int numRefs : { 6, 8 } )
    {
      for( unsigned i = 0; i < num_cases; ++i )
      {
        unsigned srcStride = rng.get( w + 2, 128 );
        unsigned dstStride = rng.get( w + 2, 128 );

        if( !check_one_applyBlock( ref, opt, srcStride, dstStride, w, h, bitDepth, numRefs, gBD ) )
        {
          return false;
        }
      }
      // Test scenarios with high noise (as corner case) - dst buffer having high variance from src buffer.
      unsigned srcStride = rng.get( w + 2, 128 );
      unsigned dstStride = rng.get( w + 2, 128 );

      if( !check_one_applyBlock( ref, opt, srcStride, dstStride, w, h, bitDepth, numRefs, g2 ) )
      {
        return false;
      }
    }
  }

  return true;
}

#if defined( TARGET_SIMD_X86 ) && defined( REAL_TARGET_X86 )
// applyBlock of the current SIMD level against the SSE4.1 kernel, exactly (the C core differs by up to 1 from the
// SIMD kernels): every block size and number of references, 8 and 10 bit, random, extreme and noisy references; the
// whole destination buffer is compared, so writes outside the block are caught.
static bool check_applyBlockExact( MCTF* sse, MCTF* opt, unsigned num_cases )
{
  printf( "Testing MCTF::applyBlock against SSE4.1, exactly\n" );
  DimensionGenerator rng;
  for( int w : { 4, 8, 12, 16, 24, 32 } )
  for( int h : { 4, 8, 16, 32 } )
  for( int bitDepth : { 8, 10 } )
  for( int numRefs = 0; numRefs <= 2 * VVENC_MCTF_RANGE; numRefs++ )
  for( unsigned c = 0; c < std::max( 1u, num_cases / 8 ); c++ )
  {
    const int maxVal   = ( 1 << bitDepth ) - 1;
    const int kind     = rng.get( 0, 2 );   // 0: random, 1: extremes 0 / max, 2: references close to the source
    const unsigned srcStride = rng.get( w + 2, 128 );
    const unsigned dstStride = rng.get( w + 2, 128 );
    std::vector<Pel> srcBuf( srcStride * ( h + 2 ) );
    for( auto& v : srcBuf ) v = Pel( kind == 1 ? ( rng.get( 0, 1 ) ? maxVal : 0 ) : rng.get( 0, maxVal ) );
    std::vector<Pel> refBuf( std::max( 1, numRefs ) * w * h + w );
    for( size_t i = 0; i < refBuf.size(); i++ )
    {
      const int s = srcBuf[srcStride + ( i % ( w * h ) ) / w * srcStride + i % w];
      refBuf[i] = Pel( kind == 1 ? ( rng.get( 0, 1 ) ? maxVal : 0 ) : kind == 2 ? Clip3( 0, maxVal, s + int( rng.get( 0, 8 ) ) - 4 ) : rng.get( 0, maxVal ) );
    }
    const Pel* correctedPics[2 * VVENC_MCTF_RANGE];
    int verror[2 * VVENC_MCTF_RANGE];
    double refStrengths[2 * VVENC_MCTF_RANGE];
    for( int i = 0; i < 2 * VVENC_MCTF_RANGE; i++ )
    {
      correctedPics[i] = refBuf.data() + ( i < numRefs ? i * w * h : 0 );
      verror[i]        = rng.get( 0, 200 );   // both sides of the 50 / 100 error thresholds
      refStrengths[i]  = 0.2 + 0.1 * rng.get( 0, 10 );
    }
    const double weightScaling = 0.2 + 0.05 * rng.get( 0, 20 );
    const double sigmaSq       = 400.0 + 100.0 * rng.get( 0, 50 );

    std::vector<Pel> dstSse( dstStride * ( h + 2 ), Pel( 0x5a5a ) ), dstOpt( dstStride * ( h + 2 ), Pel( 0x5a5a ) );
    CPelBuf src( srcBuf.data() + srcStride, srcStride, w, h );
    PelBuf  dstS( dstSse.data() + dstStride, dstStride, w, h ), dstO( dstOpt.data() + dstStride, dstStride, w, h );
    const CompArea blk( COMP_Y, VVENC_CHROMA_420, Area( 0, 0, w, h ) );
    const ClpRng clpRng{ bitDepth };
    sse->m_applyBlock( src, dstS, blk, clpRng, correctedPics, numRefs, verror, refStrengths, weightScaling, sigmaSq );
    opt->m_applyBlock( src, dstO, blk, clpRng, correctedPics, numRefs, verror, refStrengths, weightScaling, sigmaSq );
    if( dstSse != dstOpt )
    {
      printf( "FAILED applyBlock exact w=%d h=%d bitDepth=%d numRefs=%d kind=%d\n", w, h, bitDepth, numRefs, kind );
      return false;
    }
  }
  return true;
}
#endif

template<ChannelType Ch, int NumTaps, typename G>
static bool check_one_applyFrac( MCTF* ref, MCTF* opt, unsigned orgStride, unsigned dstStride, int w, int h,
                                 int xFilterIndex, int yFilterIndex, int bitDepth, G input_generator )
{
  CHECK( orgStride < w, "OrgStride must be greater than or equal to width" );
  CHECK( dstStride < w, "DstStride must be greater than or equal to width" );

  std::ostringstream sstm;
  sstm << "applyFrac" << NumTaps << "Tap_" << ( Ch == CH_L ? 8 : 4 ) << "x"
       << " orgStride=" << orgStride << " dstStride=" << dstStride << " w=" << w << " h=" << h;

  const int channelIndex = static_cast<int>( Ch ); // Chroma or Luma.
  const int centreTapOffset = 3;

  std::vector<Pel> orgBuf( orgStride * ( h + 3 * centreTapOffset ) );
  // the same canary in both destinations, compared over the whole stride, catches writes past the block
  std::vector<Pel> dst_ref( dstStride * h, Pel( 0x5a5a ) );
  std::vector<Pel> dst_opt( dstStride * h, Pel( 0x5a5a ) );

  std::generate( orgBuf.begin(), orgBuf.end(), input_generator );

  Pel* org = orgBuf.data() + centreTapOffset * orgStride + centreTapOffset;

  if( NumTaps == 4 )
  {
    const int16_t* xFilter = MCTF::m_interpolationFilter4[xFilterIndex];
    const int16_t* yFilter = MCTF::m_interpolationFilter4[yFilterIndex];

    ref->m_applyFrac[channelIndex][1]( org, orgStride, dst_ref.data(), dstStride, w, h, xFilter, yFilter, bitDepth );
    opt->m_applyFrac[channelIndex][1]( org, orgStride, dst_opt.data(), dstStride, w, h, xFilter, yFilter, bitDepth );
  }
  else
  {
    const int16_t* xFilter = MCTF::m_interpolationFilter8[xFilterIndex];
    const int16_t* yFilter = MCTF::m_interpolationFilter8[yFilterIndex];

    ref->m_applyFrac[channelIndex][0]( org, orgStride, dst_ref.data(), dstStride, w, h, xFilter, yFilter, bitDepth );
    opt->m_applyFrac[channelIndex][0]( org, orgStride, dst_opt.data(), dstStride, w, h, xFilter, yFilter, bitDepth );
  }

  return compare_values_2d( sstm.str(), dst_ref.data(), dst_opt.data(), h, dstStride, dstStride );
}

template<ChannelType Ch, int NumTaps>
static bool check_applyFrac( MCTF* ref, MCTF* opt, int w, int h )
{
  printf( "Testing MCTF::applyFrac%dTap_%dx w=%d h=%d\n", NumTaps, Ch == CH_L ? 8 : 4, w, h );

  DimensionGenerator rng;
  constexpr int motionVectorFactor = 16;

  for( unsigned bitDepth : { 8, 10 } )
  {
    InputGenerator<TCoeff> g{ bitDepth, /*is_signed=*/false };

    for( int xIndex = 0; xIndex < motionVectorFactor; ++xIndex )
    {
      for( int yIndex = 0; yIndex < motionVectorFactor; ++yIndex )
      {
        // Stride is often the width of a video frame, so use the width of 8K as an upper bound.
        unsigned orgStride = rng.get( w, g_fastUnitTest ? 512 : 8192 );
        unsigned dstStride = rng.get( w, g_fastUnitTest ? 512 : 8192 );
        if( !check_one_applyFrac<Ch, NumTaps>( ref, opt, orgStride, dstStride, w, h, xIndex, yIndex, bitDepth, g ) )
        {
          return false;
        }
      }
    }
  }

  return true;
}

template<typename G>
static bool check_one_applyPlanarCorrection( MCTF* ref, MCTF* opt, unsigned orgStride, unsigned dstStride, int size,
                                             int bitDepth, uint16_t motionerror, G input_generator )
{
  CHECK( orgStride < size, "OrgStride must be greater than or equal to width" );
  CHECK( dstStride < size, "DstStride must be greater than or equal to width" );

  std::ostringstream sstm;
  sstm << "applyPlanarCorrection orgStride=" << orgStride << " dstStride=" << dstStride << " w=" << size
       << " h=" << size << " motionerror=" << motionerror;

  std::vector<Pel> org( orgStride * size );
  std::vector<Pel> dst_ref( dstStride * size );
  std::vector<Pel> dst_opt( dstStride * size );

  // Initialize source buffers.
  std::generate( org.begin(), org.end(), input_generator );
  std::generate( dst_ref.begin(), dst_ref.end(), input_generator );
  dst_opt = dst_ref;

  const ClpRng clpRng{ bitDepth };
  ref->m_applyPlanarCorrection( org.data(), orgStride, dst_ref.data(), dstStride, size, size, clpRng, motionerror );
  opt->m_applyPlanarCorrection( org.data(), orgStride, dst_opt.data(), dstStride, size, size, clpRng, motionerror );
  return compare_values_2d( sstm.str(), dst_ref.data(), dst_opt.data(), size, size, dstStride );
}

static bool check_applyPlanarCorrection( MCTF* ref, MCTF* opt, unsigned num_cases, int size )
{
  printf( "Testing MCTF::applyPlanarCorrection w=%d h=%d\n", size, size );
  InputGenerator<TCoeff> g{ 10, /*is_signed=*/false };
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    for( int bitDepth = 8; bitDepth <= 10; bitDepth += 2 )
    {
      unsigned orgStride = rng.get( size, 128 );
      unsigned dstStride = rng.get( size, 128 );
      uint16_t motionerror = rng.get( 1, 32 );
      if( !check_one_applyPlanarCorrection( ref, opt, orgStride, dstStride, size, bitDepth, motionerror, g ) )
      {
        return false;
      }
    }
  }

  return true;
}

template<bool lowRes, typename G>
static bool check_one_motionErrorLumaFrac8( MCTF* ref, MCTF* opt, unsigned orgStride, unsigned bufStride, unsigned w,
                                            unsigned h, unsigned xFilterIndex, unsigned yFilterIndex, int bitDepth,
                                            unsigned besterror, G input_generator )
{
  CHECK( orgStride < w, "OrgStride must be greater than or equal to width" );
  CHECK( bufStride < w, "BufStride must be greater than or equal to width" );
  CHECK( w % 8, "Width must be a multiple of eight" );
  CHECK( h % 8, "Height must be a multiple of eight" );

  std::ostringstream sstm;
  sstm << "motionErrorLumaFrac8 orgStride=" << orgStride << " bufStride=" << bufStride << " w=" << w << " h=" << h
       << " bitDepth" << bitDepth << " besterror=" << besterror;

  std::vector<Pel> org( orgStride * h );
  // Initialize source buffer.
  std::generate( org.begin(), org.end(), input_generator );

  int channelIndex;
  const int16_t* xFilter;
  const int16_t* yFilter;

  if( lowRes )
  {
    channelIndex = 1;
    xFilter = MCTF::m_interpolationFilter4[xFilterIndex];
    yFilter = MCTF::m_interpolationFilter4[yFilterIndex];
  }
  else
  {
    channelIndex = 0;
    xFilter = MCTF::m_interpolationFilter8[xFilterIndex];
    yFilter = MCTF::m_interpolationFilter8[yFilterIndex];
  }

  // Common buffer size used for m_motionErrorLumaFrac8[0] and m_motionErrorLumaFrac8[1].
  std::vector<Pel> buf( bufStride * ( h + 10 ) + 3 );
  std::generate( buf.begin(), buf.end(), input_generator );
  const Pel* buff = buf.data() + 3 * bufStride + 3;

  int error_ref = ref->m_motionErrorLumaFrac8[channelIndex]( org.data(), orgStride, buff, bufStride, w, h, xFilter,
                                                             yFilter, bitDepth, besterror );
  int error_opt = opt->m_motionErrorLumaFrac8[channelIndex]( org.data(), orgStride, buff, bufStride, w, h, xFilter,
                                                             yFilter, bitDepth, besterror );
  return compare_value( sstm.str(), error_ref, error_opt );
}

template<bool lowRes>
static bool check_motionErrorLumaFrac8( MCTF* ref, MCTF* opt, int w, int h )
{
  printf( "Testing MCTF::motionErrorLumaFrac8 w=%d h=%d\n", w, h );
  InputGenerator<TCoeff> g{ 10 };
  DimensionGenerator rng;

  constexpr unsigned motionVectorFactor = 16;
  constexpr unsigned bitDepth = 10;

  // index 0 is a full-sample position: the kernels are called with at most one of the two at 0
  for( unsigned xIndex = 0; xIndex < motionVectorFactor; ++xIndex )
  {
    for( unsigned yIndex = xIndex ? 0 : 1; yIndex < motionVectorFactor; ++yIndex )
    {
      // Stride is often the width of a video frame, so use the width of 8K as an upper bound.
      unsigned orgStride = rng.get( w, g_fastUnitTest ? 512 : 8192 );
      unsigned bufStride = rng.get( w, g_fastUnitTest ? 512 : 8192 );
      unsigned besterror = INT_MAX;
      if( !check_one_motionErrorLumaFrac8<lowRes>( ref, opt, orgStride, bufStride, w, h, xIndex, yIndex, bitDepth,
                                                   besterror, g ) )
      {
        return false;
      }
    }
  }

  return true;
}

// One case of the column kernels (the horizontal pass, then the vertical pass per vector) against the per-vector 4-tap
// kernel of the reference (exact errors, no early exit). The rows are filtered once as the column needs them and once with
// one more row above, read from the second row on, as a column reusing the rows of a column that started a row higher.
static bool check_one_motionErrorLumaFracColumn( MCTF* ref, MCTF* opt, const Pel* org, unsigned orgStride, const Pel* buff, unsigned bufStride,
                                                 int w, int h, int bitDepth, const int16_t* xFilter, int num, const int16_t* const* yFilter,
                                                 const int* rowOffset )
{
  const int maxOffset = *std::max_element( rowOffset, rowOffset + num );
  std::vector<Pel> filtered( 36 * 32 );
  for( int above = 0; above <= 1 && h + 3 + maxOffset + above <= 36; above++ )
  {
    int error[4];
    opt->m_filterColumn4( buff - above * bufStride, bufStride, w, h + 3 + maxOffset + above, xFilter, bitDepth, filtered.data() );
    opt->m_motionErrorLumaFracColumn( org, orgStride, filtered.data() + above * w, w, h, num, yFilter, rowOffset, bitDepth, error );
    for( int i = 0; i < num; i++ )
    {
      std::ostringstream sstm;
      sstm << "motionErrorLumaFracColumn w=" << w << " h=" << h << " bitDepth=" << bitDepth << " rows above " << above << " vector " << i << " of " << num;
      const int expected = ref->m_motionErrorLumaFrac8[1]( org, orgStride, buff + rowOffset[i] * bufStride, bufStride, w, h, xFilter, yFilter[i],
                                                           bitDepth, INT_MAX );
      if( !compare_value( sstm.str(), expected, error[i] ) )
      {
        return false;
      }
    }
  }
  return true;
}

// The column kernel against the per-vector 4-tap kernel of the reference: up to 4 vectors with their own vertical
// filter and row offset, 8- and 10-bit, inputs outside the sample range.
static bool check_motionErrorLumaFracColumn( MCTF* ref, MCTF* opt, unsigned num_cases )
{
  printf( "Testing MCTF::motionErrorLumaFracColumn\n" );

  // Always the extremes: the largest block, four vectors one row down (the most buffered rows), every horizontal filter,
  // samples at both ends of the sample range and beyond it.
  {
    constexpr int      w = 32, h = 32;
    constexpr unsigned stride = 64;
    const Pel extremes[4] = { 0, 1023, -512, 1535 };
    std::vector<Pel> org( stride * h ), buf( stride * ( h + 8 ) );
    for( int y = 0; y < h; y++ )
    {
      for( int x = 0; x < (int) stride; x++ )
      {
        org[y * stride + x] = extremes[( x + y ) & 3];
      }
    }
    for( int y = 0; y < h + 8; y++ )
    {
      for( int x = 0; x < (int) stride; x++ )
      {
        buf[y * stride + x] = extremes[( x + 2 * y ) & 3];
      }
    }
    const Pel*     buff         = buf.data() + 2 * stride + 2;
    const int16_t* yFilter[4]   = { MCTF::m_interpolationFilter4[0], MCTF::m_interpolationFilter4[5], MCTF::m_interpolationFilter4[8], MCTF::m_interpolationFilter4[11] };
    const int      rowOffset[4] = { 1, 1, 1, 1 };
    for( int bitDepth : { 8, 10 } )
    {
      for( int xIndex = 1; xIndex < 16; xIndex++ )
      {
        if( !check_one_motionErrorLumaFracColumn( ref, opt, org.data(), stride, buff, stride, w, h, bitDepth, MCTF::m_interpolationFilter4[xIndex], 4,
                                                  yFilter, rowOffset ) )
        {
          return false;
        }
      }
    }
  }

  InputGenerator<TCoeff> g{ 10 };
  DimensionGenerator rng;

  for( unsigned c = 0; c < num_cases; c++ )
  {
    const int w        = rng.get( 1, 2 ) * 16;
    const int h        = rng.get( 1, 4 ) * 8;
    const int bitDepth = rng.get( 0, 1 ) ? 10 : 8;
    const int num      = rng.get( 1, 4 );
    const unsigned orgStride = rng.get( w, 512 );
    const unsigned bufStride = rng.get( w, 512 );

    std::vector<Pel> org( orgStride * h );
    std::vector<Pel> buf( bufStride * ( h + 10 ) + 3 );
    std::generate( org.begin(), org.end(), g );
    std::generate( buf.begin(), buf.end(), g );
    const Pel* buff = buf.data() + 3 * bufStride + 3;

    const int16_t* xFilter = MCTF::m_interpolationFilter4[rng.get( 1, 15 )];
    const int16_t* yFilter[4];
    int rowOffset[4];
    for( int i = 0; i < num; i++ )
    {
      yFilter[i]   = MCTF::m_interpolationFilter4[rng.get( 0, 15 )];
      rowOffset[i] = rng.get( 0, 1 );
    }
    if( !check_one_motionErrorLumaFracColumn( ref, opt, org.data(), orgStride, buff, bufStride, w, h, bitDepth, xFilter, num, yFilter, rowOffset ) )
    {
      return false;
    }
  }
  return true;
}

template<typename G>
static bool check_one_motionErrorLumaInt8( MCTF* ref, MCTF* opt, unsigned orgStride, unsigned bufStride, unsigned w,
                                           unsigned h, unsigned besterror, G input_generator )
{
  CHECK( orgStride < w, "OrgStride must be greater than or equal to width" );
  CHECK( bufStride < w, "BufStride must be greater than or equal to width" );
  CHECK( w % 8, "Width must be a multiple of eight" );
  CHECK( h % 8, "Height must be a multiple of eight" );

  std::ostringstream sstm;
  sstm << "motionErrorLumaInt8 orgStride=" << orgStride << " bufStride=" << bufStride << " w=" << w << " h=" << h
       << " besterror=" << besterror;

  std::vector<Pel> org( orgStride * h );
  std::vector<Pel> buf( bufStride * h );

  // Initialize source buffers.
  std::generate( org.begin(), org.end(), input_generator );
  std::generate( buf.begin(), buf.end(), input_generator );

  int error_ref = ref->m_motionErrorLumaInt8( org.data(), orgStride, buf.data(), bufStride, w, h, besterror );
  int error_opt = opt->m_motionErrorLumaInt8( org.data(), orgStride, buf.data(), bufStride, w, h, besterror );
  return compare_value( sstm.str(), error_ref, error_opt );
}

static bool check_motionErrorLumaInt8( MCTF* ref, MCTF* opt, unsigned num_cases, int w, int h )
{
  printf( "Testing MCTF::motionErrorLumaInt8 w=%d h=%d\n", w, h );
  InputGenerator<TCoeff> g{ 10 };
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    unsigned orgStride = rng.get( w, 128 );
    unsigned bufStride = rng.get( w, 128 );
    unsigned besterror = INT_MAX;
    if( !check_one_motionErrorLumaInt8( ref, opt, orgStride, bufStride, w, h, besterror, g ) )
    {
      return false;
    }
  }

  // The early exit: with besterror at the error of the first r rows (and one below and above), the kernel must return
  // the exact error when it is not above besterror and a value above besterror otherwise.
  for( unsigned i = 0; i < num_cases; ++i )
  {
    const unsigned orgStride = rng.get( w, 128 );
    const unsigned bufStride = rng.get( w, 128 );
    std::vector<Pel> org( orgStride * h );
    std::vector<Pel> buf( bufStride * h );
    std::generate( org.begin(), org.end(), g );
    std::generate( buf.begin(), buf.end(), g );
    const int exact = ref->m_motionErrorLumaInt8( org.data(), orgStride, buf.data(), bufStride, w, h, INT_MAX );
    for( int rows = 1; rows <= h; rows++ )
    {
      const int prefix = ref->m_motionErrorLumaInt8( org.data(), orgStride, buf.data(), bufStride, w, rows, INT_MAX );
      for( int besterror : { prefix - 1, prefix, prefix + 1 } )
      {
        const int error = opt->m_motionErrorLumaInt8( org.data(), orgStride, buf.data(), bufStride, w, h, besterror );
        if( exact <= besterror ? error != exact : error <= besterror )
        {
          printf( "FAILED motionErrorLumaInt8 early exit w=%d h=%d besterror=%d: exact %d, returned %d\n", w, h, besterror, exact, error );
          return false;
        }
      }
    }
  }
  return true;
}

// The four-position kernel against the one-position reference. The positions' samples have different amplitudes, so their
// errors lie far apart; besterror runs over the errors of the first rows of every position (and one below and above).
// The contract per position is the one-position kernel's: the exact error when it is not above besterror, a value above
// besterror otherwise.
static bool check_motionErrorLumaInt4( MCTF* ref, MCTF* opt, unsigned num_cases, int w, int h )
{
  if( ( w & 15 ) || w * h > MCTF::MAX_EXACT_INT_AREA )
  {
    return true;
  }
  printf( "Testing MCTF::motionErrorLumaInt4 w=%d h=%d\n", w, h );
  InputGenerator<Pel> g{ 10, /*is_signed=*/false };
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    const unsigned orgStride = rng.get( w, 128 );
    const unsigned bufStride = rng.get( w, 128 );
    std::vector<Pel> org( orgStride * h );
    std::vector<Pel> buf( 4 * bufStride * h );
    std::generate( org.begin(), org.end(), [&]() { return Pel( g() >> 7 ); } );
    const Pel* refs[4];
    for( int k = 0; k < 4; k++ )
    {
      Pel* block = buf.data() + k * bufStride * h;
      std::generate( block, block + bufStride * h, [&]() { return Pel( g() >> ( 3 * k ) ); } );
      refs[k] = block;
    }

    int exact[4], errors[4];
    for( int k = 0; k < 4; k++ )
    {
      exact[k] = ref->m_motionErrorLumaInt8( org.data(), orgStride, refs[k], bufStride, w, h, INT_MAX );
    }
    opt->m_motionErrorLumaInt4( org.data(), orgStride, refs, bufStride, w, h, INT_MAX, errors );
    for( int k = 0; k < 4; k++ )
    {
      std::ostringstream sstm;
      sstm << "motionErrorLumaInt4 w=" << w << " h=" << h << " position " << k;
      if( !compare_value( sstm.str(), exact[k], errors[k] ) )
      {
        return false;
      }
    }

    // besterror from each position in turn: from the position of the smallest error it lies below all four running sums,
    // which is when the kernel may stop early
    for( int k0 = 0; k0 < 4; k0++ )
    {
      for( int rows = 1; rows <= h; rows++ )
      {
        const int prefix = ref->m_motionErrorLumaInt8( org.data(), orgStride, refs[k0], bufStride, w, rows, INT_MAX );
        for( int besterror : { prefix - 1, prefix, prefix + 1 } )
        {
          opt->m_motionErrorLumaInt4( org.data(), orgStride, refs, bufStride, w, h, besterror, errors );
          // bound k: the smallest of besterror and the errors of the positions before k
          int bound = besterror;
          for( int k = 0; k < 4; k++ )
          {
            if( exact[k] <= bound ? errors[k] != exact[k] : errors[k] <= bound )
            {
              printf( "FAILED motionErrorLumaInt4 early exit w=%d h=%d besterror=%d: position %d exact %d, returned %d\n", w, h, besterror, k, exact[k], errors[k] );
              return false;
            }
            bound = std::min( bound, exact[k] );
          }
        }
      }
    }
  }
  return true;
}

// calcVar's mean uses a Log2(w)+Log2(h) shift, so the optimized path only
// matches the scalar reference for power-of-two block sizes. MCTF edge blocks
// can be non-power-of-two multiples of 8 (e.g. 24), where the optimized result
// intentionally follows the x86 calcVarSse behavior instead; those sizes are
// not exercised here. For the power-of-two sizes below both paths are
// integer-exact up to the final /256.0 divide, so an exact compare is valid.
static bool check_calcVar( MCTF* ref, MCTF* opt, unsigned num_cases, int w, int h )
{
  printf( "Testing MCTF::calcVar w=%d h=%d\n", w, h );
  InputGenerator<Pel> gen{ 10, /*is_signed=*/false };

  for( unsigned i = 0; i < num_cases; ++i )
  {
    const ptrdiff_t  stride = w + 8;  // stride != width
    std::vector<Pel> buf( stride * h );
    std::generate( buf.begin(), buf.end(), gen );

    std::ostringstream sstm;
    sstm << "MCTF::calcVar w=" << w << " h=" << h;
    const double varRef = ref->m_calcVar( buf.data(), stride, w, h );
    const double varOpt = opt->m_calcVar( buf.data(), stride, w, h );
    if( !compare_value( sstm.str(), varRef, varOpt ) )
    {
      return false;
    }
  }

  return true;
}

static bool test_MCTF()
{
  MCTF ref{ /*enableOpt=*/false };
  MCTF opt{ /*enableOpt=*/true };

  unsigned num_cases = NUM_CASES;
  bool passed = true;

  std::vector<unsigned> sizes = { 4, 8, 16, 24, 32, 40, 48, 56, 64 };
  for( unsigned w : sizes )
  {
    for( unsigned h : sizes )
    {
      passed = check_applyBlock( &ref, &opt, num_cases, w, h ) && passed;
    }
  }
#if defined( TARGET_SIMD_X86 ) && defined( REAL_TARGET_X86 )
  {
    if( g_simdExtension != "SSE41" && g_simdExtension != "SCALAR" && vvenc_set_SIMD_extension( "SSE41" ) )
    {
      MCTF sse{ /*enableOpt=*/true };
      vvenc_set_SIMD_extension( g_simdExtension.c_str() );
      passed = check_applyBlockExact( &sse, &opt, num_cases ) && passed;
    }
  }
#endif

  for( unsigned w : sizes )
  {
    for( unsigned h : sizes )
    {
      // applyFrac4Tap_4x testing.
      passed = check_applyFrac<CH_C, /*NumTaps=*/4>( &ref, &opt, w, h ) && passed;
      // applyFrac6Tap_4x testing.
      passed = check_applyFrac<CH_C, /*NumTaps=*/6>( &ref, &opt, w, h ) && passed;

      if( w >= 8 && h >= 8 )
      {
        // applyFrac4Tap_8x testing.
        passed = check_applyFrac<CH_L, /*NumTaps=*/4>( &ref, &opt, w, h ) && passed;
        // applyFrac6Tap_8x testing.
        passed = check_applyFrac<CH_L, /*NumTaps=*/6>( &ref, &opt, w, h ) && passed;
      }
    }
  }

  for( int size = 4; size <= 32; size *= 2 )
  {
    passed = check_applyPlanarCorrection( &ref, &opt, num_cases, size ) && passed;
  }

  for( unsigned w = 8; w <= 64; w += 8 )
  {
    for( unsigned h = 8; h <= 64; h += 8 )
    {
      // motionErrorLumaFrac4 testing.
      passed = check_motionErrorLumaFrac8</*lowRes=*/true>( &ref, &opt, w, h ) && passed;
      // motionErrorLumaFrac6 testing.
      passed = check_motionErrorLumaFrac8</*lowRes=*/false>( &ref, &opt, w, h ) && passed;

      passed = check_motionErrorLumaInt8( &ref, &opt, num_cases, w, h ) && passed;
      passed = check_motionErrorLumaInt4( &ref, &opt, num_cases, w, h ) && passed;
    }
  }
  passed = check_motionErrorLumaFracColumn( &ref, &opt, num_cases ) && passed;

  for( int w : { 8, 16, 32, 64 } )
  {
    for( int h : { 8, 16, 32, 64 } )
    {
      passed = check_calcVar( &ref, &opt, num_cases, w, h ) && passed;
    }
  }
  return passed;
}
#endif

#if ENABLE_SIMD_OPT_BDOF
template<typename G>
static bool check_one_biDirOptFlow( InterPredInterpolation* ref, InterPredInterpolation* opt, int width, int height,
                                    ptrdiff_t dstStride, int shift, int offset, int limit, ClpRng clpRng, unsigned bitDepth,
                                    G input_generator )
{
  CHECK( width % 8, "Width must be a multiple of eight" );
  CHECK( height % 8, "Height must be a multiple of eight" );

  std::ostringstream sstm;
  sstm << "biDirOptFlow width=" << width << " height=" << height << " shift=" << shift << " offset=" << offset
       << " limit=" << limit;

  int srcStride  = width + 2 * BDOF_EXTEND_SIZE + 2;
  int gradStride = width + 2 * BDOF_EXTEND_SIZE;

  // need to add 2 samples to allow SIMD reads of 6 values by using 128-bit read
  std::vector<Pel> srcY0 ( srcStride  * ( height + 2 ) + 2 );
  std::vector<Pel> srcY1 ( srcStride  * ( height + 2 ) + 2 );
  std::vector<Pel> gradX0( gradStride * ( height + 2 ) + 2 );
  std::vector<Pel> gradX1( gradStride * ( height + 2 ) + 2 );
  std::vector<Pel> gradY0( gradStride * ( height + 2 ) + 2 );
  std::vector<Pel> gradY1( gradStride * ( height + 2 ) + 2 );
  std::vector<Pel> dstYref( dstStride * height );
  std::vector<Pel> dstYopt( dstStride * height );

  // Initialize source buffers.
  std::generate( srcY0.begin(),  srcY0.end(),  input_generator );
  std::generate( srcY1.begin(),  srcY1.end(),  input_generator );
  std::generate( gradX0.begin(), gradX0.end(), input_generator );
  std::generate( gradX1.begin(), gradX1.end(), input_generator );
  std::generate( gradY0.begin(), gradY0.end(), input_generator );
  std::generate( gradY1.begin(), gradY1.end(), input_generator );

  ref->xFpBiDirOptFlow( srcY0.data(), srcY1.data(), gradX0.data(), gradX1.data(), gradY0.data(), gradY1.data(), width,
                        height, dstYref.data(), dstStride, shift, offset, limit, clpRng, bitDepth );
  opt->xFpBiDirOptFlow( srcY0.data(), srcY1.data(), gradX0.data(), gradX1.data(), gradY0.data(), gradY1.data(), width,
                        height, dstYopt.data(), dstStride, shift, offset, limit, clpRng, bitDepth );
  return compare_values_2d( sstm.str(), dstYref.data(), dstYopt.data(), height, (unsigned) dstStride );
}

static bool check_biDirOptFlow( InterPredInterpolation* ref, InterPredInterpolation* opt, unsigned num_cases, int width,
                                int height )
{
  printf( "Testing InterPred::xFpBiDirOptFlow w=%d h=%d\n", width, height );
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    // Width is either 8 or 16.
    // DstStride is a multiple of eight in the range width to 128 inclusive.
    unsigned dstStride = rng.get( width, 128, 8 );

    for( int bitDepth : { 8, 10 } )
    {
      InputGenerator<Pel> g{ (unsigned) bitDepth };
      const unsigned shift = IF_INTERNAL_PREC + 1 - bitDepth;
      const int offset = ( 1 << ( shift - 1 ) ) + 2 * IF_INTERNAL_OFFS;
      const int limit = ( 1 << 4 ) - 1;
      ClpRng clpRng{ bitDepth };

      if( !check_one_biDirOptFlow( ref, opt, width, height, dstStride, shift, offset, limit, clpRng, bitDepth, g ) )
      {
        return false;
      }
    }
  }

  return true;
}

// xApplyBDOF on predictions as xPredInterBlk leaves them (unpadded one-sample border); 16-wide blocks take
// xFpBDOF16 (gradients, sums and average in one pass) where it is set
class BDOFTester : public InterPredInterpolation
{
public:
  void apply( const std::vector<Pel> pred[2], int width, int height, Pel* dst, int dstStride, const ClpRng& clpRng )
  {
    // copied for every call: the gradient path pads the predictions in place
    for( int list = 0; list < 2; list++ )
    {
      std::copy( pred[list].begin(), pred[list].end(), m_filteredBlockTmp[2 + list][COMP_Y] );
    }
    PelBuf dstBuf( dst, dstStride, width, height );
    xApplyBDOF( dstBuf, clpRng );
  }
};

// a prediction (block and border) of one of the patterns: random, smooth ramp + small noise (unclipped motion), flat
// (zero gradient sums), flat in one direction, extreme values
static void fillBdofPrediction( std::vector<Pel>& pred, int stride, int pattern )
{
  const int gx = rand() % 401 - 200, gy = rand() % 401 - 200, base = rand() % 12001 - 6000;
  for( size_t i = 0; i < pred.size(); i++ )
  {
    const int x = int( i % stride ), y = int( i / stride );
    switch( pattern )
    {
    case 0:  pred[i] = Pel( rand() % 32768 - 16384 ); break;
    case 1:  pred[i] = Pel( base + gx * x + gy * y + rand() % 7 - 3 ); break;
    case 2:  pred[i] = Pel( base ); break;
    case 3:  pred[i] = Pel( base + gx * x ); break;
    default: pred[i] = rand() & 1 ? Pel( 32767 - rand() % 4 ) : Pel( -32768 + rand() % 4 ); break;
    }
  }
}

static bool check_BDOF16( unsigned num_cases, int width, int height )
{
  printf( "Testing InterPred::xApplyBDOF w=%d h=%d\n", width, height );
  BDOFTester ref, opt;
  ref.init( /*enableOpt=*/false );
  opt.init( /*enableOpt=*/true );

  const int predStride = width + 2 * BDOF_EXTEND_SIZE + 2;
  std::vector<Pel> pred[2] = { std::vector<Pel>( predStride * ( height + 4 ) ), std::vector<Pel>( predStride * ( height + 4 ) ) };
  const int dstStride = 128;
  std::vector<Pel> dstRef( dstStride * height ), dstOpt( dstStride * height );

  for( unsigned i = 0; i < num_cases; ++i )
  {
    for( int pattern = 0; pattern < 5; pattern++ )
    {
      for( int bitDepth : { 8, 10 } )
      {
        fillBdofPrediction( pred[0], predStride, pattern );
        fillBdofPrediction( pred[1], predStride, pattern );
        const ClpRng clpRng{ bitDepth };
        ref.apply( pred, width, height, dstRef.data(), dstStride, clpRng );
        opt.apply( pred, width, height, dstOpt.data(), dstStride, clpRng );

        std::ostringstream sstm;
        sstm << "xApplyBDOF width=" << width << " height=" << height << " pattern=" << pattern << " bitDepth=" << bitDepth;
        if( !compare_values_2d( sstm.str(), dstRef.data(), dstOpt.data(), height, width, dstStride ) )
        {
          return false;
        }
      }
    }
  }
  return true;
}

// A bi-predicted block whose predictions are black and white (10-bit 0 and 1023, a flash between the references) on a
// ramp seen in list 0 only: every 6x6 window sum of dI is 36 * 1023, above 16 bits, and the refinement moves the result.
static bool check_biDirOptFlow_blackWhite( InterPredInterpolation* ref, InterPredInterpolation* opt, int width, int height )
{
  printf( "Testing InterPred::xFpBiDirOptFlow black/white w=%d h=%d\n", width, height );
  const int srcStride  = width + 2 * BDOF_EXTEND_SIZE + 2;
  const int gradStride = width + 2 * BDOF_EXTEND_SIZE;

  std::vector<Pel> srcY0 ( srcStride  * ( height + 2 ) + 2, -8192 );
  std::vector<Pel> srcY1 ( srcStride  * ( height + 2 ) + 2,  8176 );
  std::vector<Pel> gradX0( gradStride * ( height + 2 ) + 2,    64 );
  std::vector<Pel> gradY0( gradX0 );
  std::vector<Pel> gradX1( gradStride * ( height + 2 ) + 2,     0 );
  std::vector<Pel> gradY1( gradX1 );
  const ptrdiff_t  dstStride = width;
  std::vector<Pel> dstYref( dstStride * height );
  std::vector<Pel> dstYopt( dstStride * height );

  for( int bitDepth : { 8, 10 } )
  {
    const unsigned shift  = IF_INTERNAL_PREC + 1 - bitDepth;
    const int      offset = ( 1 << ( shift - 1 ) ) + 2 * IF_INTERNAL_OFFS;
    const int      limit  = ( 1 << 4 ) - 1;
    ClpRng clpRng{ bitDepth };

    ref->xFpBiDirOptFlow( srcY0.data(), srcY1.data(), gradX0.data(), gradX1.data(), gradY0.data(), gradY1.data(), width,
                          height, dstYref.data(), dstStride, shift, offset, limit, clpRng, bitDepth );
    opt->xFpBiDirOptFlow( srcY0.data(), srcY1.data(), gradX0.data(), gradX1.data(), gradY0.data(), gradY1.data(), width,
                          height, dstYopt.data(), dstStride, shift, offset, limit, clpRng, bitDepth );

    std::ostringstream sstm;
    sstm << "biDirOptFlow black/white width=" << width << " height=" << height << " bitDepth=" << bitDepth;
    if( !compare_values_2d( sstm.str(), dstYref.data(), dstYopt.data(), height, (unsigned) dstStride ) )
    {
      return false;
    }
  }
  return true;
}

template<typename G>
static bool check_one_gradFilter( InterPredInterpolation* ref, InterPredInterpolation* opt, int width, int height,
                                  int srcStride, int gradStride, G input_generator, bool padding )
{
  std::ostringstream sstm;
  sstm << "gradFilter width=" << width << " height=" << height << " padding=" << padding;

  int widthG = width + 2;
  int heightG = height + 2;

  std::vector<Pel> src( srcStride * heightG );
  std::vector<Pel> gradX_ref( gradStride * heightG );
  std::vector<Pel> gradY_ref( gradStride * heightG );
  std::vector<Pel> gradX_opt( gradStride * heightG );
  std::vector<Pel> gradY_opt( gradStride * heightG );

  // Initialize source buffer.
  std::generate( src.begin(), src.end(), input_generator );

  const int bitDepth = 10; // Unused in gradFilter.

  if( padding )
  {
    ref->xFpBDOFGradFilter( src.data(), srcStride, widthG, heightG, gradStride, gradX_ref.data(), gradY_ref.data(),
                            bitDepth );
    opt->xFpBDOFGradFilter( src.data(), srcStride, widthG, heightG, gradStride, gradX_opt.data(), gradY_opt.data(),
                            bitDepth );
  }
  else
  {
    ref->xFpProfGradFilter( src.data(), srcStride, widthG, heightG, gradStride, gradX_ref.data(), gradY_ref.data(),
                            bitDepth );
    opt->xFpProfGradFilter( src.data(), srcStride, widthG, heightG, gradStride, gradX_opt.data(), gradY_opt.data(),
                            bitDepth );
  }

  bool res_gradX = compare_values_2d( sstm.str(), gradX_ref.data(), gradX_opt.data(), heightG, ( unsigned )gradStride );
  bool res_gradY = compare_values_2d( sstm.str(), gradY_ref.data(), gradY_opt.data(), heightG, ( unsigned )gradStride );

  return res_gradX && res_gradY;
}

static bool check_gradFilter( InterPredInterpolation* ref, InterPredInterpolation* opt, unsigned num_cases, int width,
                              int height )
{
  printf( "Testing InterPred::gradFilter w=%d h=%d\n", width, height );
  InputGenerator<Pel> g{ 14 }; // Signed 14 bit.
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    unsigned srcStride = rng.get( width + 2, 128 );
    unsigned gradStride = rng.get( width + 2, 128 );

    for( auto padding : { true, false } )
    {
      if( !check_one_gradFilter( ref, opt, width, height, srcStride, gradStride, g, padding ) )
      {
        return false;
      }
    }
  }

  return true;
}

template<typename G>
static bool check_one_padDmvr( InterPredInterpolation* ref, InterPredInterpolation* opt, int width, int height,
                               int srcStride, int dstStride, int padSize, G input_generator )
{
  std::ostringstream sstm;
  sstm << "padDmvr width=" << width << " height=" << height << " padSize=" << padSize;

  std::vector<Pel> src( srcStride * height );

  int dstHeight = height + 2 * padSize;
  std::vector<Pel> dst_ref( dstStride * dstHeight );
  std::vector<Pel> dst_opt( dstStride * dstHeight );

  std::generate( src.begin(), src.end(), input_generator );

  // Calculate pointer to actual image area in destination.
  Pel* dst_ref_img = dst_ref.data() + padSize * dstStride + padSize;
  Pel* dst_opt_img = dst_opt.data() + padSize * dstStride + padSize;

  ref->xFpPadDmvr( src.data(), srcStride, dst_ref_img, dstStride, width, height, padSize );
  opt->xFpPadDmvr( src.data(), srcStride, dst_opt_img, dstStride, width, height, padSize );

  return compare_values_2d( sstm.str(), dst_ref.data(), dst_opt.data(), dstHeight, ( unsigned )dstStride );
}

static bool check_padDmvr( InterPredInterpolation* ref, InterPredInterpolation* opt, unsigned num_cases, int width,
                           int height, int padSize )
{
  printf( "Testing InterPred::xFpPadDmvr w=%d h=%d padSize=%d\n", width, height, padSize );
  InputGenerator<Pel> g{ 14 };
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    unsigned srcStride = rng.get( width + 8, 128 );
    unsigned dstStride = rng.get( width + 2 * padSize, 128 );

    if( !check_one_padDmvr( ref, opt, width, height, srcStride, dstStride, padSize, g ) )
    {
      return false;
    }
  }

  return true;
}

// The unfused PROF path of xPredAffineBlk: border copy into a 6x6 window, then xFpProfGradFilter and
// xFpApplyPROF of the given implementation.
static void affinePROF4x4_unfused( InterPredInterpolation* ip, Pel* dst, int dstStride, const Pel* pred, int predStride,
                                   const Pel* ref, int refStride, int borderShift, const int16_t* dMvXY, bool bi,
                                   int shiftNum, Pel offset, const ClpRng& clpRng )
{
  const int extStride = 8, gradStride = 6;
  Pel ext[6 * extStride], gradX[6 * gradStride], gradY[6 * gradStride];
  int dMvX[16], dMvY[16];
  for( int y = -1; y < 5; y++ )
  {
    for( int x = -1; x < 5; x++ )
    {
      const bool inside = x >= 0 && x < 4 && y >= 0 && y < 4;
      ext[( y + 1 ) * extStride + x + 1] =
        inside ? pred[y * predStride + x] : Pel( ( ref[y * refStride + x] << borderShift ) - IF_INTERNAL_OFFS );
    }
  }
  for( int i = 0; i < 16; i++ )
  {
    dMvX[i] = dMvXY[2 * i];
    dMvY[i] = dMvXY[2 * i + 1];
  }
  ip->xFpProfGradFilter( ext, extStride, 6, 6, gradStride, gradX, gradY, clpRng.bd );
  ip->xFpApplyPROF( dst, dstStride, ext + extStride + 1, extStride, 4, 4, gradX + gradStride + 1, gradY + gradStride + 1,
                    gradStride, dMvX, dMvY, 4, bi, shiftNum, offset, clpRng );
}

// The per-sub-block luma loop that xFpAffineLumaCU replaces (xPredAffineBlk): MV per sub-block, m_if's 4x4 filters by
// case, then the unfused PROF of the given implementation (its gradient filter and PROF).
static void affineLumaCU_perSubblock( InterPredInterpolation* ip, InterpolationFilter& filter, const InterPredInterpolation::AffineLumaCU& cu,
                                      bool prof, bool bi )
{
  const bool isLast = !prof && !bi;
  Pel ext[8 * 6];
  for( int h = 0; h < cu.height; h += 4 )
  {
    for( int w = 0; w < cu.width; w += 4 )
    {
      const int x = 2 + w, y = 2 + h;
      int mvHor = cu.mvScaleHor + cu.dMvHorX * x + cu.dMvVerX * y;
      int mvVer = cu.mvScaleVer + cu.dMvHorY * x + cu.dMvVerY * y;
      roundAffineMv( mvHor, mvVer, cu.roundShift );
      Mv mv( mvHor, mvVer );
      mv.clipToStorageBitDepth();
      cu.storedMv[( h / 4 ) * cu.storedMvStride + w / 4] = mv;
      mvHor = std::min( cu.horMax, std::max( cu.horMin, mv.hor ) );
      mvVer = std::min( cu.verMax, std::max( cu.verMin, mv.ver ) );
      const int  xFrac = mvHor & 15, yFrac = mvVer & 15;
      const Pel* ref   = cu.ref + ( h + ( mvVer >> 4 ) ) * cu.refStride + w + ( mvHor >> 4 );
      Pel*       dst   = prof ? ext + 8 + 1 : cu.dst + h * cu.dstStride + w;
      const int  dstStride = prof ? 8 : cu.dstStride;
      if( xFrac && yFrac )
        filter.filter4x4( COMP_Y, ref, cu.refStride, dst, dstStride, 4, 4, xFrac, yFrac, isLast, CHROMA_420, cu.clpRng );
      else if( !yFrac )
        filter.filterHor( COMP_Y, ref, cu.refStride, dst, dstStride, 4, 4, xFrac, isLast, CHROMA_420, cu.clpRng );
      else
        filter.filterVer( COMP_Y, ref, cu.refStride, dst, dstStride, 4, 4, yFrac, true, isLast, CHROMA_420, cu.clpRng );
      const Pel* refNearest = ref + ( yFrac >> 3 ) * cu.refStride + ( xFrac >> 3 );
      if( prof )
        affinePROF4x4_unfused( ip, cu.dst + h * cu.dstStride + w, cu.dstStride, dst, 8, refNearest, cu.refStride, cu.shiftNum, cu.dMvXY,
                               bi, cu.shiftNum, cu.offset, cu.clpRng );
    }
  }
}

static bool check_affineLumaCU( InterPredInterpolation* ref, InterPredInterpolation* opt )
{
  if( !opt->xFpAffineLumaCU[0][0] )
  {
    return true; // No CU kernel at this SIMD level: xPredAffineBlk keeps the per-sub-block loop.
  }
  printf( "Testing InterPred::xFpAffineLumaCU\n" );
  InterpolationFilter filterOpt, filterRef;
  filterOpt.initInterpolationFilter( true );
  filterRef.initInterpolationFilter( false );
  DimensionGenerator rng;

  // A 256x256 picture with the encoder's margin for CTU 128 (CTUSize + 16), so every read of the MV clip window is in
  // the buffer; MVs reach well past the window on every side.
  const int picSize = 256, margin = 128 + 16, stride = picSize + 2 * margin;
  std::vector<Pel> pic( stride * ( picSize + 2 * margin ) );
  std::vector<Pel> dstOpt( 128 * 128 ), dstSimd( 128 * 128 ), dstScalar( 128 * 128 );
  std::vector<Mv>  mvOpt( 32 * 32 ), mvSimd( 32 * 32 ), mvScalar( 32 * 32 );
  int16_t dMvXY[32];

  for( int content = 0; content < 4; content++ )   // random, all 0, all maximum, 0 / maximum checkerboard
  {
    for( int bitDepth : { 8, 10 } )
    {
      const int maxVal = ( 1 << bitDepth ) - 1;
      for( int i = 0; i < int( pic.size() ); i++ )
      {
        pic[i] = Pel( content == 0 ? rand() & maxVal : content == 1 ? 0 : content == 2 ? maxVal : ( ( i + i / stride ) & 1 ) * maxVal );
      }
      for( int log2W = 3; log2W <= 7; log2W++ )
      {
        for( int log2H = 3; log2H <= 7; log2H++ )
        {
          for( int prof = 0; prof < 2; prof++ )
          {
            for( bool bi : { false, true } )
            {
              InterPredInterpolation::AffineLumaCU cu;
              const int width = 1 << log2W, height = 1 << log2H;
              const int x0 = rng.get( 0, picSize - width, 8 ), y0 = rng.get( 0, picSize - height, 8 );
              cu.ref       = pic.data() + ( margin + y0 ) * stride + margin + x0;
              cu.refStride = stride;
              cu.dstStride = 128;
              cu.width     = width;
              cu.height    = height;
              // control-point MVs in 1/16 sample, up to 400 samples away, so the window clip acts on every side; a 64x64
              // CU takes the four-parameter model with mvLT (0, 0) and mvRT (16, 0) instead: its sub-block in column c
              // and row r gets the MV (c, r), so the 256 sub-blocks cover every fraction pair once
              auto randMv = [&] { return Mv( int( rand() % 12801 ) - 6400, int( rand() % 12801 ) - 6400 ); };
              const bool everyFraction = log2W == 6 && log2H == 6;
              const Mv mvLT = everyFraction ? Mv( 0, 0 ) : randMv();
              const Mv mvRT = everyFraction ? Mv( 16, 0 ) : mvLT + Mv( int( rand() % 257 ) - 128, int( rand() % 257 ) - 128 );
              const Mv mvLB = mvLT + Mv( int( rand() % 257 ) - 128, int( rand() % 257 ) - 128 );
              const bool sixParam = !everyFraction && ( rand() & 1 );
              cu.dMvHorX = ( mvRT - mvLT ).hor * ( 1 << ( MAX_CU_DEPTH - log2W ) );
              cu.dMvHorY = ( mvRT - mvLT ).ver * ( 1 << ( MAX_CU_DEPTH - log2W ) );
              cu.dMvVerX = sixParam ? ( mvLB - mvLT ).hor * ( 1 << ( MAX_CU_DEPTH - log2H ) ) : -cu.dMvHorY;
              cu.dMvVerY = sixParam ? ( mvLB - mvLT ).ver * ( 1 << ( MAX_CU_DEPTH - log2H ) ) : cu.dMvHorX;
              cu.mvScaleHor      = mvLT.hor * ( 1 << MAX_CU_DEPTH );
              cu.mvScaleVer      = mvLT.ver * ( 1 << MAX_CU_DEPTH );
              cu.roundShift      = MAX_CU_DEPTH - 4 + MV_FRACTIONAL_BITS_INTERNAL;
              cu.horMin          = ( -128 - 8 - x0 + 1 ) * 16;
              cu.horMax          = ( picSize + 8 - x0 - 1 ) * 16;
              cu.verMin          = ( -128 - 8 - y0 + 1 ) * 16;
              cu.verMax          = ( picSize + 8 - y0 - 1 ) * 16;
              cu.storedMvStride  = 32;
              std::generate( dMvXY, dMvXY + 32, [] { return int16_t( rand() % 63 - 31 ); } );
              cu.dMvXY           = dMvXY;
              cu.shiftNum        = std::max<int>( 2, IF_INTERNAL_PREC - bitDepth );
              cu.offset          = ( 1 << ( cu.shiftNum - 1 ) ) + IF_INTERNAL_OFFS;
              cu.clpRng          = ClpRng{ bitDepth };

              InterPredInterpolation::AffineLumaCU a = cu, b = cu, c = cu;
              a.dst = dstOpt.data();    a.storedMv = mvOpt.data();
              b.dst = dstSimd.data();   b.storedMv = mvSimd.data();
              c.dst = dstScalar.data(); c.storedMv = mvScalar.data();
              const Pel guard = 0x5a5a;   // the kernel must write nothing outside the CU
              std::fill( dstOpt.begin(), dstOpt.end(), guard );
              opt->xFpAffineLumaCU[prof][bi]( a );
              affineLumaCU_perSubblock( opt, filterOpt, b, prof, bi );
              affineLumaCU_perSubblock( ref, filterRef, c, prof, bi );

              std::ostringstream sstm;
              sstm << "affineLumaCU " << width << "x" << height << " bd=" << bitDepth << " prof=" << prof << " bi=" << bi
                   << " content=" << content << " sixParam=" << sixParam;
              bool outsideKept = true;
              for( int i = 0; i < int( dstOpt.size() ); i++ )
              {
                outsideKept &= ( i / 128 < height && i % 128 < width ) || dstOpt[i] == guard;
              }
              if( everyFraction )
              {
                std::set<int> fractionPairs;   // the test's own check: every pair once
                for( int i = 0; i < 256; i++ )
                {
                  fractionPairs.insert( ( mvOpt[( i / 16 ) * 32 + i % 16].hor & 15 ) + 16 * ( mvOpt[( i / 16 ) * 32 + i % 16].ver & 15 ) );
                }
                CHECK( fractionPairs.size() != 256, "the 64x64 CU does not cover every fraction pair" );
              }
              if( !outsideKept )
              {
                printf( "%s: written outside the CU\n", sstm.str().c_str() );
                return false;
              }
              if( !compare_values_2d( sstm.str() + " vs per-sub-block SIMD", dstSimd.data(), dstOpt.data(), height, width, 128 )
                  || !compare_values_2d( sstm.str() + " vs per-sub-block scalar", dstScalar.data(), dstOpt.data(), height, width, 128 )
                  || !compare_values_2d( sstm.str() + " MVs", ( const int* ) mvSimd.data(), ( const int* ) mvOpt.data(), height / 4,
                                         2 * width / 4, 2 * 32 ) )
              {
                return false;
              }
            }
          }
        }
      }
    }
  }

  return true;
}

static bool test_InterPred()
{
  InterPredInterpolation ref;
  InterPredInterpolation opt;

  ref.init( /*enableOpt=*/false );
  opt.init( /*enableOpt=*/true );

  unsigned num_cases = NUM_CASES;
  bool passed = true;

  passed = check_biDirOptFlow( &ref, &opt, num_cases, 8, 16 ) && passed;
  passed = check_biDirOptFlow( &ref, &opt, num_cases, 16, 8 ) && passed;
  passed = check_biDirOptFlow( &ref, &opt, num_cases, 16, 16 ) && passed;

  passed = check_BDOF16( num_cases, 16, 16 ) && passed;
  passed = check_BDOF16( num_cases, 16, 8 ) && passed;
  passed = check_BDOF16( num_cases, 8, 16 ) && passed;

  passed = check_biDirOptFlow_blackWhite( &ref, &opt, 8, 16 ) && passed;
  passed = check_biDirOptFlow_blackWhite( &ref, &opt, 16, 8 ) && passed;
  passed = check_biDirOptFlow_blackWhite( &ref, &opt, 16, 16 ) && passed;

  for( unsigned w : { 4, 8, 16, 32 } )
  {
    for( unsigned h : { 4, 8, 16, 32 } )
    {
      passed = check_gradFilter( &ref, &opt, num_cases, w, h ) && passed;
    }
  }

  passed = check_affineLumaCU( &ref, &opt ) && passed;

  // padSize=1
  for( unsigned width : { 7, 11 } )
  {
    for( unsigned height : { 7, 11 } )
    {
      passed = check_padDmvr( &ref, &opt, num_cases, width, height, 1 ) && passed;
    }
  }

  // padSize=2
  for( unsigned width : { 15, 23 } )
  {
    for( unsigned height : { 15, 23 } )
    {
      passed = check_padDmvr( &ref, &opt, num_cases, width, height, 2 ) && passed;
    }
  }

  return passed;
}
#endif

#if ENABLE_SIMD_OPT_DIST
static bool check_fixWeightedSSE( RdCost* ref, RdCost* opt, unsigned num_cases, int width, int height )
{
  printf( "Testing RdCost::fixWeightedSSE %dx%d\n", width, height );

  std::ostringstream sstm;
  sstm << "fixWeightedSSE" << " w=" << width << " h=" << height;

  DimensionGenerator rng;
  InputGenerator<Pel> g14{ 14 };
  InputGenerator<uint32_t> g17{ 17, /*is_signed=*/false };

  bool passed = true;
  for( unsigned i = 0; i < num_cases; i++ )
  {
    int org_stride = rng.get( width, g_fastUnitTest ? 256 : 1024 );
    int cur_stride = rng.get( width, g_fastUnitTest ? 256 : 1024 );
    std::vector<Pel> orgBuf( org_stride * height );
    std::vector<Pel> curBuf( cur_stride * height );

    DistParam dtParam;
    dtParam.org.buf = orgBuf.data();
    dtParam.cur.buf = curBuf.data();
    dtParam.org.width = width;
    dtParam.org.height = height;
    dtParam.cur.stride = cur_stride;
    dtParam.org.stride = org_stride;
    dtParam.bitDepth = 10;

    std::generate( orgBuf.begin(), orgBuf.end(), g14 );
    std::generate( curBuf.begin(), curBuf.end(), g14 );
    uint32_t fixedPTweight = g17();

    Distortion sum_ref = ref->m_fxdWtdPredPtr( dtParam, fixedPTweight );
    Distortion sum_opt = opt->m_fxdWtdPredPtr( dtParam, fixedPTweight );
    passed = compare_value( sstm.str(), sum_ref, sum_opt ) && passed;
  }
  return passed;
}

static bool check_SAD( RdCost* ref, RdCost* opt, unsigned num_cases, int width, int height )
{
  std::ostringstream sstm;
  sstm << "RdCost::m_afpDistortFunc[0][DF_SAD" << width << "] "
       << " w=" << width << " h=" << height;
  printf( "Testing %s\n", sstm.str().c_str() );

  DimensionGenerator rng;
  InputGenerator<Pel> g10{ 10, /*is_signed=*/false };

  bool passed = true;
  for( unsigned i = 0; i < num_cases; i++ )
  {
    int org_stride = rng.get( width, g_fastUnitTest ? 256 : 1024 );
    int cur_stride = rng.get( width, g_fastUnitTest ? 256 : 1024 );
    std::vector<Pel> orgBuf( org_stride * height );
    std::vector<Pel> curBuf( cur_stride * height );

    DistParam dtParam;
    dtParam.org.buf = orgBuf.data();
    dtParam.org.stride = org_stride;
    dtParam.cur.buf = curBuf.data();
    dtParam.cur.stride = cur_stride;
    dtParam.org.width = width;
    dtParam.org.height = height;
    dtParam.bitDepth = 10;
    dtParam.subShift = rng.get( 0, 1 );
    dtParam.applyWeight = 0; // applyWeight appears to be always zero.

    std::generate( orgBuf.begin(), orgBuf.end(), g10 );
    std::generate( curBuf.begin(), curBuf.end(), g10 );

    const int index = DF_SAD + log2( width );
    Distortion sum_ref = ref->m_afpDistortFunc[0][index]( dtParam );
    Distortion sum_opt = opt->m_afpDistortFunc[0][index]( dtParam );
    passed = compare_value( sstm.str(), sum_ref, sum_opt ) && passed;

    // only the generic C function, which DF_SAD2 replaces, stops early; the SIMD versions sum all rows. A result above
    // the threshold has to stay above it, which is all the callers check.
    if( width == 2 )
    {
      dtParam.maximumDistortionForEarlyExit = rng.get( 0, 2 * 1023 * height );
      const bool exitRef = ref->m_afpDistortFunc[0][index]( dtParam ) > dtParam.maximumDistortionForEarlyExit;
      const bool exitOpt = opt->m_afpDistortFunc[0][index]( dtParam ) > dtParam.maximumDistortionForEarlyExit;
      passed = compare_value( sstm.str() + " above maximumDistortionForEarlyExit", exitRef, exitOpt ) && passed;
    }
  }
  return passed;
}

// The motion search's four-position SADs against one call per position. Besides random samples, the largest difference
// in both signs: bi-prediction search doubles the original and subtracts the other prediction, so it reaches 2046 - 0
// and -1023 - 1023. With a threshold, a result may be a partial sum, as long as it is on the same side of the threshold
// as the full one, which is all the callers check.
static bool check_SADFourPositions( RdCost* ref, RdCost* opt, unsigned num_cases, int width, int height )
{
  const int log2Width = log2( width );
  const FpSadFourPositions sadFourPositions = opt->m_afpSadFourPositions[log2Width];
  if( sadFourPositions == nullptr )
  {
    return true;
  }

  std::ostringstream sstm;
  sstm << "RdCost::m_afpSadFourPositions " << " w=" << width << " h=" << height;
  printf( "Testing %s\n", sstm.str().c_str() );

  DimensionGenerator rng;
  InputGenerator<Pel> g10{ 10, /*is_signed=*/false };

  bool passed = true;
  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int org_stride = rng.get( width, 256 );
    const int cur_stride = rng.get( width, 256 );
    std::vector<Pel> orgBuf( org_stride * height );
    std::vector<Pel> curBuf( 4 * cur_stride * height );
    switch( i % 3 )
    {
      case 0:
        // each position with its own amplitude, over a small original, so their SADs differ widely
        std::generate( orgBuf.begin(), orgBuf.end(), [&]() { return Pel( g10() >> 7 ); } );
        for( size_t n = 0; n < curBuf.size(); n++ )
        {
          curBuf[n] = g10() >> ( 3 * ( n / ( cur_stride * height ) ) );
        }
        break;
      case 1:
        std::fill( orgBuf.begin(), orgBuf.end(), 2046 );
        std::fill( curBuf.begin(), curBuf.end(), 0 );
        break;
      default:
        std::fill( orgBuf.begin(), orgBuf.end(), -1023 );
        std::fill( curBuf.begin(), curBuf.end(), 1023 );
        break;
    }

    DistParam dtParam;
    dtParam.org.buf = orgBuf.data();
    dtParam.org.stride = org_stride;
    dtParam.cur.buf = curBuf.data();
    dtParam.cur.stride = cur_stride;
    dtParam.org.width = width;
    dtParam.org.height = height;
    dtParam.bitDepth = 10;
    dtParam.subShift = rng.get( 0, 1 );

    const Pel* const firstRef = curBuf.data();
    const int blockSize = cur_stride * height;
    const Pel* const refs[4] = { firstRef, firstRef + blockSize, firstRef + 2 * blockSize, firstRef + 3 * blockSize };
    Distortion sads[4], sadsWithThreshold[4];
    sadFourPositions( dtParam, refs, sads );
    // just below one position's SAD, so that position must not lose its place because another one is above already
    dtParam.maximumDistortionForEarlyExit = sads[rng.get( 0, 3 )];
    dtParam.maximumDistortionForEarlyExit -= dtParam.maximumDistortionForEarlyExit > 0 ? 1 : 0;
    sadFourPositions( dtParam, refs, sadsWithThreshold );
    const Distortion threshold = dtParam.maximumDistortionForEarlyExit;
    dtParam.maximumDistortionForEarlyExit = MAX_DISTORTION;
    for( int k = 0; k < 4; k++ )
    {
      dtParam.cur.buf = refs[k];
      const Distortion full = ref->m_afpDistortFunc[0][DF_SAD + log2Width]( dtParam );
      passed = compare_value( sstm.str(), full, sads[k] ) && passed;
      passed = compare_value( sstm.str() + " above maximumDistortionForEarlyExit", full > threshold, sadsWithThreshold[k] > threshold ) && passed;
      // a position at or below the threshold may become the search's new best: it must have its whole SAD, not a partial
      // one from an exit taken because other positions were above already
      if( full <= threshold )
      {
        passed = compare_value( sstm.str() + " at or below maximumDistortionForEarlyExit", full, sadsWithThreshold[k] ) && passed;
      }
    }
  }
  return passed;
}

static bool check_SSE( RdCost* ref, RdCost* opt, unsigned num_cases, int width, int height )
{
  std::ostringstream sstm;
  sstm << "RdCost::m_afpDistortFunc[0][DF_SSE" << width << "] "
       << " w=" << width << " h=" << height;
  printf( "Testing %s\n", sstm.str().c_str() );

  DimensionGenerator rng;
  InputGenerator<Pel> g10{ 10, /*is_signed=*/false };

  bool passed = true;
  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int org_stride = rng.get( width, g_fastUnitTest ? 256 : 1024 );
    const int cur_stride = rng.get( width, g_fastUnitTest ? 256 : 1024 );
    std::vector<Pel> orgBuf( org_stride * height );
    std::vector<Pel> curBuf( cur_stride * height );
    std::generate( orgBuf.begin(), orgBuf.end(), g10 );
    std::generate( curBuf.begin(), curBuf.end(), g10 );

    DistParam dtParam;
    dtParam.org.buf    = orgBuf.data();
    dtParam.org.stride = org_stride;
    dtParam.cur.buf    = curBuf.data();
    dtParam.cur.stride = cur_stride;
    dtParam.org.width  = width;
    dtParam.org.height = height;
    dtParam.bitDepth   = 10;

    const int index = DF_SSE + log2( width );
    passed = compare_value( sstm.str(), ref->m_afpDistortFunc[0][index]( dtParam ), opt->m_afpDistortFunc[0][index]( dtParam ) ) && passed;
  }
  return passed;
}

static bool check_SADX5( RdCost* ref, RdCost* opt, unsigned num_cases, int width, int height, bool isCalCentrePos )
{
  std::ostringstream sstm;
  sstm << "RdCost::xGetSAD" << width << "X5"
       << " w=" << width << " h=" << height << " isCalCentrePos=" << std::boolalpha << isCalCentrePos;
  printf( "Testing %s\n", sstm.str().c_str() );

  DimensionGenerator rng;
  InputGenerator<Pel> g10{ 10, /*is_signed=*/false };

  constexpr int kMargin = 4; // per-row horizontal margin (X5 kernel moves the ptr +/-4).

  bool passed = true;
  for( unsigned i = 0; i < num_cases; i++ )
  {
    // subShift is always 1 in real encodings (set in InterPrediction::xProcessDMVR).
    constexpr int subShift = 1;
    const int minStride = width + 2 * kMargin;
    const int stride = rng.get( minStride, g_fastUnitTest ? 256 : 1024 );

    std::vector<Pel> orgBuf( stride * height );
    std::vector<Pel> curBuf( stride * height );

    std::generate( orgBuf.begin(), orgBuf.end(), g10 );
    std::generate( curBuf.begin(), curBuf.end(), g10 );

    const Pel* orgPtr = orgBuf.data() + kMargin;
    const Pel* curPtr = curBuf.data() + kMargin;

    DistParam dtRef = ref->setDistParam( orgPtr, curPtr, stride, stride, /*bitDepth=*/10, COMP_Y, width, height,
                                         subShift, /*isDMVR=*/true );
    DistParam dtOpt = opt->setDistParam( orgPtr, curPtr, stride, stride, /*bitDepth=*/10, COMP_Y, width, height,
                                         subShift, /*isDMVR=*/true );

    std::array<Distortion, 5> costRef;
    std::array<Distortion, 5> costOpt;

    dtRef.dmvrSadX5( dtRef, costRef.data(), isCalCentrePos );
    dtOpt.dmvrSadX5( dtOpt, costOpt.data(), isCalCentrePos );

    for( int k = 0; k < 5; k++ )
    {
      if( !isCalCentrePos && k == 2 )
      {
        continue;
      }
      passed = compare_value( sstm.str(), costRef[k], costOpt[k] ) && passed;
    }
  }
  return passed;
}

// DF_HAD_STOP(_fast) returns the sum so far after a row of tiles once it exceeds the limit, and the kernels' rows of tiles
// differ in height (x86 AVX2 sums 16 or 32 rows of a square block at a time, the scalar kernel 8 or 16), so the partial
// sums differ. Each kernel is checked for what the encoder relies on: the whole sum when it does not exceed the limit,
// otherwise a sum above the limit and at most the whole sum. The limits go through 0, 1/8, ..., 8/8 of the whole sum.
static bool check_HAD_stop( const std::string& context, RdCost* ref, RdCost* opt, DistParam& dtParam, bool fast,
                            unsigned& eighths, bool stoppedEarly[2] )
{
  const Distortion whole = ref->m_afpDistortFunc[0][fast ? DF_HAD_fast : DF_HAD]( dtParam );
  const Distortion limit = whole * ( eighths++ % 9 ) / 8;
  dtParam.maximumDistortionForEarlyExit = limit;

  bool passed = true;
  RdCost* kernels[2] = { ref, opt };
  for( int k = 0; k < 2; k++ )
  {
    const Distortion sum = kernels[k]->m_afpDistortFunc[0][fast ? DF_HAD_STOP_fast : DF_HAD_STOP]( dtParam );
    if( whole <= limit ? sum != whole : sum <= limit || sum > whole )
    {
      std::cerr << "failed: " << context << ( k ? " opt" : " ref" ) << "\n"
                << "  whole=" << whole << "  limit=" << limit << "  stop=" << sum << "\n";
      passed = false;
    }
    stoppedEarly[k] |= sum < whole;
  }
  return passed;
}

// generic: test the general-size entry DF_HAD(_fast), which the encoder also calls for every block size, instead of the
// entry for this width
// stop: test DF_HAD_STOP(_fast), the general-size entry that may stop after a row of tiles, with limits from 0 to the
// whole sum
static bool check_HADs( RdCost* ref, RdCost* opt, unsigned num_cases, int width, int height, bool fast, bool generic,
                        bool stop = false )
{
  std::ostringstream sstm;
  const char* fast_str = fast ? "_fast" : "";
  sstm << "RdCost::m_afpDistortFunc[0][DF_HAD";
  if( stop )
  {
    sstm << "_STOP";
  }
  else if( !generic )
  {
    sstm << width;
  }
  sstm << fast_str << "] " << " w=" << width << " h=" << height;
  printf( "Testing %s\n", sstm.str().c_str() );

  const int index = ( fast ? DF_HAD_fast : DF_HAD ) + ( generic ? 0 : log2( width ) );
  unsigned  eighths = 0;                         // the first limit is 0: random residuals stop after the first row
  bool      stoppedEarly[2] = { false, false };  // ref, opt

  DimensionGenerator rng;
  InputGenerator<Pel> g10{ 10, /*is_signed=*/false };

  bool passed = true;
  for( unsigned i = 0; i < num_cases; i++ )
  {
    int org_stride = rng.get( width, g_fastUnitTest ? 256 : 1024 );
    int cur_stride = rng.get( width, g_fastUnitTest ? 256 : 1024 );
    std::vector<Pel> orgBuf( org_stride * height );
    std::vector<Pel> curBuf( cur_stride * height );

    DistParam dtParam;
    dtParam.org.buf = orgBuf.data();
    dtParam.org.stride = org_stride;
    dtParam.cur.buf = curBuf.data();
    dtParam.cur.stride = cur_stride;
    dtParam.org.width = width;
    dtParam.org.height = height;
    dtParam.bitDepth = 10;
    dtParam.applyWeight = 0; // applyWeight appears to be always zero.

    if( i + 3 < num_cases )
    {
      std::generate( orgBuf.begin(), orgBuf.end(), g10 );
      std::generate( curBuf.begin(), curBuf.end(), g10 );
    }
    else
    {
      // The last three cases have the largest residuals the kernels get, which give the transforms' largest values:
      // bi-prediction motion estimation compares against 2 * org - pred, which is not clipped, so at 10 bits org
      // ranges from -1023 to 2046 and residuals reach +-2046. All positive, all negative, and with random signs.
      const unsigned signs = num_cases - 1 - i;   // 2: all positive, 1: all negative, 0: random
      for( int y = 0; y < height; y++ )
      {
        for( int x = 0; x < width; x++ )
        {
          const bool positive = signs == 2 || ( signs == 0 && ( rand() & 1 ) );
          orgBuf[y * org_stride + x] = positive ? 2046 : -1023;
          curBuf[y * cur_stride + x] = positive ? 0 : 1023;
        }
      }
    }

    if( stop )
    {
      passed = check_HAD_stop( sstm.str(), ref, opt, dtParam, fast, eighths, stoppedEarly ) && passed;
      continue;
    }
    Distortion sum_ref = ref->m_afpDistortFunc[0][( DFunc )( index )]( dtParam );
    Distortion sum_opt = opt->m_afpDistortFunc[0][( DFunc )( index )]( dtParam );
    passed = compare_value( sstm.str(), sum_ref, sum_opt ) && passed;
  }

  // Constant residuals put everything into the DC coefficient, whose value can pass 16 bits while all others are 0.
  // These lie on both sides of the values where that coefficient leaves 16 bits in the later butterfly stages.
  for( const int residual : { 511, -511, 512, -512, 1023, -1023, 1024, -1024 } )
  {
    std::vector<Pel> orgBuf( width * height, Pel( std::max( residual, 0 ) ) );
    std::vector<Pel> curBuf( width * height, Pel( std::max( -residual, 0 ) ) );

    DistParam dtParam;
    dtParam.org.buf = orgBuf.data();
    dtParam.org.stride = width;
    dtParam.cur.buf = curBuf.data();
    dtParam.cur.stride = width;
    dtParam.org.width = width;
    dtParam.org.height = height;
    dtParam.bitDepth = 10;
    dtParam.applyWeight = 0;

    if( stop )
    {
      passed = check_HAD_stop( sstm.str(), ref, opt, dtParam, fast, eighths, stoppedEarly ) && passed;
      continue;
    }
    Distortion sum_ref = ref->m_afpDistortFunc[0][( DFunc )( index )]( dtParam );
    Distortion sum_opt = opt->m_afpDistortFunc[0][( DFunc )( index )]( dtParam );
    passed = compare_value( sstm.str(), sum_ref, sum_opt ) && passed;
  }

  if( width == 8 && height == 8 && !fast && !generic && !stop )
  {
    constexpr int orgStride = 13;
    constexpr int curStride = 17;
    std::array<Pel, orgStride * 8 + 1> org{};
    std::array<Pel, curStride * 8 + 3> cur{};
    for( int y = 0; y < 8; ++y )
    {
      for( int x = 0; x < 8; ++x )
      {
        org[1 + y * orgStride + x] = Pel( ( 37 * x + 109 * y + 13 * x * y ) & 1023 );
        cur[3 + y * curStride + x] = Pel( ( 119 * x + 11 * y + 7 * x * x ) & 1023 );
      }
    }

    const CPelBuf original( org.data() + 1, orgStride, 8, 8 );
    const CPelBuf current( cur.data() + 3, curStride, 8, 8 );
    const DistParam scalar = ref->setDistParam( original, current, 10, DF_HAD );
    const DistParam active = opt->setDistParam( original, current, 10, DF_HAD );
    for( int position = 0; position < 64; ++position )
    {
      const int x = position % 8;
      const int y = position / 8;
      Pel& orgSample = org[1 + y * orgStride + x];
      Pel& curSample = cur[3 + y * curStride + x];
      const Pel savedOrg = orgSample;
      const Pel savedCur = curSample;
      orgSample = ( position & 1 ) ? 1023 : 0;
      curSample = ( position & 1 ) ? 0 : 1023;
      const std::string label = "8x8 Hadamard parity impulse " + std::to_string( position );
      passed = compare_value( label, scalar.distFunc( scalar ), active.distFunc( active ) ) && passed;
      orgSample = savedOrg;
      curSample = savedCur;
    }
  }

  // 64 rows are at least two rows of tiles in every kernel, so a kernel that never stops early ignores the limit
  if( stop && height >= 64 && !( stoppedEarly[0] && stoppedEarly[1] ) )
  {
    std::cerr << "failed: " << sstm.str() << ( stoppedEarly[0] ? " opt" : " ref" ) << " never stops early\n";
    passed = false;
  }
  return passed;
}

// The IBC block vector bits of a line of search positions: the SIMD line against the C line, and the column (whose
// predictors and coordinates are transposed) against getBitsMultiplePredsIBC per vector. The predictors and positions
// cover the 18 bits of an Mv component, multiples of 4 for the sample-precision candidates, and both orders of the two
// predictor costs.
static bool check_bvBitsLineIBC( RdCost* ref, RdCost* opt, unsigned num_cases )
{
  printf( "Testing RdCost::m_bvBitsLineIBC\n" );
  DimensionGenerator rng;
  auto anyComponent = [&rng]( const int range ) { return int( rng.get( 0, 2 * range ) ) - range; };
  std::vector<unsigned> bitsRef( 300 ), bitsOpt( 300 );

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int range = rng.getOneOf<int>( { 8, 64, 1 << 12, ( 1 << 17 ) - 1 } );
    Mv predictors[2] = { Mv( anyComponent( range ), anyComponent( range ) ), Mv( anyComponent( range ), anyComponent( range ) ) };
    if( i & 1 )
    {
      predictors[0] = Mv( predictors[0].hor & ~3, predictors[0].ver & ~3 );
    }
    ref->setPredictorsIBC( predictors );
    opt->setPredictorsIBC( predictors );

    const int  count  = rng.get( 1, unsigned( bitsRef.size() ) );
    const int  step   = rng.getOneOf<int>( { 1, -1, 2, 4, -4, 8 } );
    const int  x0     = anyComponent( range );
    const int  y      = i % 3 ? anyComponent( range ) & ~3 : anyComponent( range );
    const bool useIMV = i % 4 != 0;

    std::ostringstream sstm;
    sstm << "bvBitsLine x0=" << x0 << " step=" << step << " count=" << count << " y=" << y << " imv=" << useIMV;
    ref->getBvBitsRowIBC( x0, step, count, y, useIMV, bitsRef.data() );
    opt->getBvBitsRowIBC( x0, step, count, y, useIMV, bitsOpt.data() );
    if( !compare_values_1d( sstm.str() + " row", bitsRef.data(), bitsOpt.data(), count ) )
    {
      return false;
    }

    opt->getBvBitsColumnIBC( y, x0, step, count, useIMV, bitsOpt.data() );
    for( int k = 0; k < count; k++ )
    {
      bitsRef[k] = ref->getBitsMultiplePredsIBC( y, x0 + k * step, useIMV );
    }
    if( !compare_values_1d( sstm.str() + " column", bitsRef.data(), bitsOpt.data(), count ) )
    {
      return false;
    }
  }
  return true;
}

static bool check_RasterFourSads( RdCost& reference, RdCost& optimized )
{
  printf( "Testing four-position raster SAD and its fallback\n" );

  for( int width : { 16, 32 } )
  {
    for( int variant = 0; variant < 7; ++variant )
    {
      const int height = variant == 3 ? width - 8 : width;
      const int bitDepth = variant == 4 ? 8 : 10;
      const int subShift = variant == 5 ? 0 : 1;
      const int refStride = width + ( variant == 6 ? 16 : 33 );
      const int orgStride = width + 5;
      const int maxSample = ( 1 << bitDepth ) - 1;
      std::vector<Pel> original( orgStride * height );
      std::vector<Pel> current( refStride * ( height + 1 ) );

      std::array<const Pel*, 4> refs;
      for( int k = 0; k < 4; ++k )
      {
        const int x = variant == 1 ? 8 * ( 3 - k ) : ( variant == 6 ? 2 : 8 ) * k;
        const int y = variant == 2 && k >= 2 ? 1 : 0;
        refs[k] = current.data() + y * refStride + x;
      }

      DistParam cost;
      optimized.setDistParam( cost, CPelBuf( original.data(), orgStride, width, height ), refs[0], refStride, bitDepth,
                              COMP_Y, subShift );
      if( cost.sadFourPositions == nullptr )
      {
        return true;
      }
      const std::string description =
          "Raster SAD width=" + std::to_string( width ) + " geometry=" + std::to_string( variant );

      InputGenerator<Pel> input( static_cast<unsigned>( bitDepth ), false );
      for( int pattern = 0; pattern < 3; ++pattern )
      {
        if( pattern == 0 )
        {
          std::generate( original.begin(), original.end(), input );
          std::generate( current.begin(), current.end(), input );
        }
        else
        {
          std::fill( original.begin(), original.end(), Pel( pattern == 1 ? 2 * maxSample : -maxSample ) );
          std::fill( current.begin(), current.end(), Pel( pattern == 1 ? 0 : maxSample ) );
        }

        DistParam scalar = cost;
        scalar.maximumDistortionForEarlyExit = MAX_DISTORTION;
        const auto scalarSad = reference.m_afpDistortFunc[0][DF_SAD + Log2( width )];
        std::array<Distortion, 4> expected;
        for( int k = 0; k < 4; ++k )
        {
          scalar.cur.buf = refs[k];
          expected[k] = scalarSad( scalar );
        }

        std::array<Distortion, 4> actual;
        for( Distortion limit : { Distortion( 0 ), expected[0], MAX_DISTORTION } )
        {
          cost.maximumDistortionForEarlyExit = limit;
          cost.sadFourPositions( cost, refs.data(), actual.data() );
          for( int k = 0; k < 4; ++k )
          {
            if( expected[k] > limit )
            {
              if( !compare_value( description + " above limit", true, actual[k] > limit ) )
              {
                return false;
              }
            }
            else if( !compare_value( description, expected[k], actual[k] ) )
            {
              return false;
            }
          }
        }
      }
    }
  }
  return true;
}

static bool check_HAD2SAD( RdCost& ref, RdCost& opt )
{
  constexpr int sizes[] = { 4, 8, 16, 32, 64, 128 };
  const auto reference = ref.m_afpDistortFunc[0][DF_HAD_2SAD];
  const auto combined  = opt.m_afpDistortFunc[0][DF_HAD_2SAD];
  alignas( 32 ) std::array<Pel, MAX_CU_SIZE * MAX_CU_SIZE> org{};
  alignas( 32 ) std::array<Pel, MAX_CU_SIZE * MAX_CU_SIZE> cur{};
  for( const int width : sizes )
  {
    for( const int height : sizes )
    {
      for( const int bitDepth : { 8, 10 } )
      {
        const int maxSample = ( 1 << bitDepth ) - 1;
        InputGenerator<Pel> samples{ static_cast<unsigned>( bitDepth ), false };
        for( int pattern = 0; pattern < 5; ++pattern )
        {
          for( int y = 0; y < height; ++y )
          {
            for( int x = 0; x < width; ++x )
            {
              Pel orgSample = samples();
              Pel curSample = samples();
              if( pattern == 0 )
              {
                curSample = orgSample;
              }
              else if( pattern == 1 )
              {
                orgSample = static_cast<Pel>( maxSample );
                curSample = 0;
              }
              else if( pattern == 2 )
              {
                orgSample = 0;
                curSample = static_cast<Pel>( maxSample );
              }
              else if( pattern == 3 )
              {
                curSample = orgSample;
                if( x == width / 2 && y == height / 2 )
                {
                  orgSample = static_cast<Pel>( maxSample );
                  curSample = 0;
                }
              }
              org[y * width + x] = orgSample;
              cur[y * width + x] = curSample;
            }
          }
          DistParam params;
          params.org      = CPelBuf( org.data(), width, width, height );
          params.cur      = CPelBuf( cur.data(), width, width, height );
          params.bitDepth = bitDepth;
          params.subShift = 0;
          const Distortion expected = reference( params );
          const Distortion actual   = combined( params );
          if( actual != expected )
          {
            std::fprintf( stderr, "HAD_2SAD %dx%d bd=%d pattern=%d: %llu vs %llu\n", width, height, bitDepth, pattern,
                          static_cast<unsigned long long>( actual ), static_cast<unsigned long long>( expected ) );
            return false;
          }
        }
      }
    }
  }
  return true;
}

static bool test_RdCost()
{
  RdCost ref;
  RdCost opt;
  ref.create( /*enableOpt=*/false );
  opt.create( /*enableOpt=*/true );

  unsigned num_cases = NUM_CASES;
  bool passed = true;
  passed = check_bvBitsLineIBC( &ref, &opt, 10 * num_cases ) && passed;
  passed = check_RasterFourSads( ref, opt ) && passed;
  passed = check_HAD2SAD( ref, opt ) && passed;
  std::array<int, 8> widths = { 1, 2, 4, 8, 16, 32, 64, 128 };
  std::array<int, 7> heights = { 2, 4, 8, 16, 32, 64, 128 };

  for( int h : heights )
  {
    for( int w : widths )
    {
      passed = check_fixWeightedSSE( &ref, &opt, num_cases, w, h ) && passed;
      passed = check_SAD( &ref, &opt, num_cases, w, h ) && passed;
      passed = check_SADFourPositions( &ref, &opt, num_cases, w, h ) && passed;

      if( w >= 2 )
      {
        passed = check_SSE( &ref, &opt, num_cases, w, h ) && passed;

        for( bool generic : { false, true } )
        {
          passed = check_HADs( &ref, &opt, num_cases, w, h, /*fast=*/true, generic ) && passed;
          passed = check_HADs( &ref, &opt, num_cases, w, h, /*fast=*/false, generic ) && passed;
        }
        passed = check_HADs( &ref, &opt, num_cases, w, h, /*fast=*/true, /*generic=*/true, /*stop=*/true ) && passed;
        passed = check_HADs( &ref, &opt, num_cases, w, h, /*fast=*/false, /*generic=*/true, /*stop=*/true ) && passed;
      }
    }
  }

  // Constraints based on DMVR::xProcessDMVR.
  for( int h : { 8, 16 } )
  {
    for( int w : { 8, 16 } )
    {
      passed = check_SADX5( &ref, &opt, num_cases, w, h, /*isCalCentrePos=*/true ) && passed;
      passed = check_SADX5( &ref, &opt, num_cases, w, h, /*isCalCentrePos=*/false ) && passed;
    }
  }

  return passed;
}
#endif // ENABLE_SIMD_OPT_DIST

#if ENABLE_SIMD_OPT_AFFINE_ME
template<typename G>
static bool check_EqualCoeffComputer( AffineGradientSearch* ref, AffineGradientSearch* opt, unsigned num_cases,
                                      G inp_gen )
{
  DimensionGenerator dim;

  static constexpr size_t buf_size = MAX_CU_SIZE * MAX_CU_SIZE;
  std::vector<Pel> residue( buf_size );
  std::vector<Pel> derivate0( buf_size );
  std::vector<Pel> derivate1( buf_size );
  Pel* pDerivate[2] = { derivate0.data(), derivate1.data() };

  static constexpr size_t coeff_size = 7;
  int64_t i64EqualCoeff_ref[coeff_size][coeff_size];
  int64_t i64EqualCoeff_opt[coeff_size][coeff_size];

  bool passed = true;

  for( int b6Param : { 0, 1 } )
  {
    std::ostringstream sstm_test;
    sstm_test << "AffineGradientSearch::EqualCoeffComputer<" << std::boolalpha << static_cast<bool>( b6Param ) << ">"
              << " Input=" << inp_gen.input_type();
    std::cout << "Testing " << sstm_test.str() << std::endl;

    // Set height and width to powers of two >= 16.
    for( int height : { 16, 32, 64, 128 } )
    {
      for( int width : { 16, 32, 64, 128 } )
      {
        for( unsigned n = 0; n < num_cases; n++ )
        {
          // Set random strides >= width.
          const int residueStride = dim.get( width, MAX_CU_SIZE );
          const int derivateStride = dim.get( width, MAX_CU_SIZE );

          // Fill input buffers with signed 10-bit data from generator.
          std::generate( residue.begin(), residue.end(), inp_gen );
          std::generate( derivate0.begin(), derivate0.end(), inp_gen );
          std::generate( derivate1.begin(), derivate1.end(), inp_gen );

          // Clear output blocks.
          std::memset( i64EqualCoeff_ref, 0, sizeof( i64EqualCoeff_ref ) );
          std::memset( i64EqualCoeff_opt, 0, sizeof( i64EqualCoeff_opt ) );

          ref->m_EqualCoeffComputer[b6Param]( residue.data(), residueStride, pDerivate, derivateStride, width, height,
                                              i64EqualCoeff_ref );
          opt->m_EqualCoeffComputer[b6Param]( residue.data(), residueStride, pDerivate, derivateStride, width, height,
                                              i64EqualCoeff_opt );

          std::ostringstream sstm_subtest;
          sstm_subtest << sstm_test.str() << " residueStride=" << residueStride << " derivateStride=" << derivateStride
                       << " width=" << width << " height=" << height;

          passed = compare_values_2d( sstm_subtest.str(), &i64EqualCoeff_ref[0][0], &i64EqualCoeff_opt[0][0],
                                      coeff_size, coeff_size ) &&
                   passed;
        }
      }
    }
  }

  return passed;
}

template<typename G>
static bool check_SobelFilter( AffineGradientSearch* ref, AffineGradientSearch* opt, unsigned num_cases, G inp_gen )
{
  DimensionGenerator dim;

  // The source has a margin of one row and column around the block, and the SIMD kernels read up to column width + 1.
  static constexpr int maxSrcStride = MAX_CU_SIZE + 8;
  std::vector<Pel> src( ( MAX_CU_SIZE + 2 ) * maxSrcStride + 8 );
  std::vector<Pel> dstRef( MAX_CU_SIZE * MAX_CU_SIZE );
  std::vector<Pel> dstOpt( MAX_CU_SIZE * MAX_CU_SIZE );

  bool passed = true;

  for( int vertical : { 0, 1 } )
  {
    std::ostringstream sstm_test;
    sstm_test << "AffineGradientSearch::" << ( vertical ? "Vertical" : "Horizontal" )
              << "SobelFilter Input=" << inp_gen.input_type();
    std::cout << "Testing " << sstm_test.str() << std::endl;

    for( unsigned n = 0; n < num_cases; n++ )
    {
      const int width     = dim.get( 8, MAX_CU_SIZE, 8 );
      const int height    = dim.get( 8, MAX_CU_SIZE, 4 );
      const int srcStride = dim.get( width + 2, maxSrcStride );
      const int dstStride = dim.get( width, MAX_CU_SIZE );

      std::generate( src.begin(), src.end(), inp_gen );
      // The same canary in both outputs, compared over the whole buffer, catches writes outside the block.
      std::fill( dstRef.begin(), dstRef.end(), Pel( 0x5a5a ) );
      std::fill( dstOpt.begin(), dstOpt.end(), Pel( 0x5a5a ) );

      Pel* block = src.data() + srcStride + 1;
      if( vertical )
      {
        ref->m_VerticalSobelFilter( block, srcStride, dstRef.data(), dstStride, width, height );
        opt->m_VerticalSobelFilter( block, srcStride, dstOpt.data(), dstStride, width, height );
      }
      else
      {
        ref->m_HorizontalSobelFilter( block, srcStride, dstRef.data(), dstStride, width, height );
        opt->m_HorizontalSobelFilter( block, srcStride, dstOpt.data(), dstStride, width, height );
      }

      std::ostringstream sstm_subtest;
      sstm_subtest << sstm_test.str() << " srcStride=" << srcStride << " dstStride=" << dstStride << " width=" << width
                   << " height=" << height;

      passed = compare_values_2d( sstm_subtest.str(), dstRef.data(), dstOpt.data(), MAX_CU_SIZE, MAX_CU_SIZE ) && passed;
    }
  }

  return passed;
}

static bool test_AffineGradientSearch()
{
  AffineGradientSearch ref{ /*enableOpt=*/false };
  AffineGradientSearch opt{ /*enableOpt=*/true };

  unsigned num_cases = NUM_CASES;
  bool passed = true;

  // Observed up to 13 bit inputs in a real encoding.
  static constexpr unsigned bd = 13;
  auto random_gen = InputGenerator<Pel>{ bd, /*is_signed=*/true };
  auto minmax_gen = MinMaxGenerator<Pel>{ bd, /*is_signed=*/true };

  passed = check_EqualCoeffComputer( &ref, &opt, num_cases, random_gen ) && passed;
  passed = check_EqualCoeffComputer( &ref, &opt, num_cases, minmax_gen ) && passed;
  passed = check_SobelFilter( &ref, &opt, num_cases, random_gen ) && passed;
  passed = check_SobelFilter( &ref, &opt, num_cases, minmax_gen ) && passed;

  return passed;
}
#endif // ENABLE_SIMD_OPT_AFFINE_ME

#if ENABLE_SIMD_OPT_BUFFER
static bool check_addAvg( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  static constexpr unsigned bd = 10;
  ClpRng clpRng{ bd };
  DimensionGenerator dim;
  // The inputs are unclipped predictions: signed, beyond the sample range at edges. Alternate first-pass outputs with
  // overshoot and random values over the whole signed 16-bit range.
  FirstPassGenerator first_pass_gen{ bd, /*extremes=*/true };
  InputGenerator<Pel> int16_gen{ 16, /*is_signed=*/true };
  auto fill = [&]( Pel* buf, size_t size, unsigned n ) {
    if( n & 1 )
      std::generate( buf, buf + size, int16_gen );
    else
      std::generate( buf, buf + size, first_pass_gen );
  };

  const unsigned shiftNum = std::max<int>( 2, ( IF_INTERNAL_PREC - bd ) ) + 1;
  const int      offset   = ( 1 << ( shiftNum - 1 ) ) + 2 * IF_INTERNAL_OFFS;

  static constexpr size_t buf_size = MAX_CU_SIZE * MAX_CU_SIZE;

  // Use xMalloc to create aligned buffers.
  Pel *src0     = ( Pel* ) xMalloc( Pel, buf_size );
  Pel *src1     = ( Pel* ) xMalloc( Pel, buf_size );
  Pel *dest_ref = ( Pel* ) xMalloc( Pel, buf_size );
  Pel *dest_opt = ( Pel* ) xMalloc( Pel, buf_size );

  bool passed = true;

  // Test addAvg with no strides.
  for( int size : { 4, 8, 16, 32, 48, 64, 128, 192 } )
  {
    std::ostringstream sstm_test;
    sstm_test << "PelBufferOps::addAvg" << " size=" << size;
    std::cout << "Testing " << sstm_test.str() << std::endl;

    for( unsigned n = 0; n < num_cases; n++ )
    {
      fill( src0, buf_size, n );
      fill( src1, buf_size, n );

      // Clear output blocks.
      memset( dest_ref, 0, buf_size * sizeof( Pel ) );
      memset( dest_opt, 0, buf_size * sizeof( Pel ) );

      ref->addAvg( src0, src1, dest_ref, size, shiftNum, offset, clpRng );
      opt->addAvg( src0, src1, dest_opt, size, shiftNum, offset, clpRng );

      passed = compare_values_1d( sstm_test.str(), dest_ref, dest_opt, buf_size ) && passed;
    }
  }

  // Test addAvg with strides.
  for( int height : { 4, 8, 16, 24, 32, 64 } )
  {
    for( int width : { 4, 8, 12, 16, 20, 24, 32, 40, 48, 64 } )
    {
      std::ostringstream sstm_test;
      sstm_test << "PelBufferOps::addAvg(strided)" << " w=" << width << " h=" << height;
      std::cout << "Testing " << sstm_test.str() << std::endl;

      for( unsigned n = 0; n < num_cases; n++ )
      {
        // Set random strides >= width.
        const int src0Stride = dim.get( width, MAX_CU_SIZE );
        const int src1Stride = dim.get( width, MAX_CU_SIZE );
        const int destStride = dim.get( width, MAX_CU_SIZE );

        fill( src0, buf_size, n );
        fill( src1, buf_size, n );

        // Clear output blocks.
        memset( dest_ref, 0, buf_size * sizeof( Pel ) );
        memset( dest_opt, 0, buf_size * sizeof( Pel ) );

        if( ( width & 15 ) == 0 )
        {
          ref->addAvg16( src0, src0Stride, src1, src1Stride, dest_ref, destStride,
                         width, height, shiftNum, offset, clpRng );
          opt->addAvg16( src0, src0Stride, src1, src1Stride, dest_opt, destStride,
                         width, height, shiftNum, offset, clpRng );
        }
        else if( ( width & 7 ) == 0 )
        {
          ref->addAvg8( src0, src0Stride, src1, src1Stride, dest_ref, destStride,
                        width, height, shiftNum, offset, clpRng );
          opt->addAvg8( src0, src0Stride, src1, src1Stride, dest_opt, destStride,
                        width, height, shiftNum, offset, clpRng );
        }
        else if( ( width & 3 ) == 0 )
        {
          ref->addAvg4( src0, src0Stride, src1, src1Stride, dest_ref, destStride,
                        width, height, shiftNum, offset, clpRng );
          opt->addAvg4( src0, src0Stride, src1, src1Stride, dest_opt, destStride,
                        width, height, shiftNum, offset, clpRng );
        }
        else // Shouldn't come here.
        {
          THROW( "Unsupported size" );
        }

        std::ostringstream sstm_subtest;
        sstm_subtest << sstm_test.str() << " src0Stride=" << src0Stride << " src1Stride=" << src1Stride
                     << " destStride=" << destStride;

        passed = compare_values_2d( sstm_subtest.str(), dest_ref, dest_opt, height, width, destStride ) && passed;
      }
    }
  }

  xFree( src0 );
  xFree( src1 );
  xFree( dest_ref );
  xFree( dest_opt );

  return passed;
}

static bool check_reco( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  static constexpr size_t buf_size = MAX_CU_SIZE * MAX_CU_SIZE;

  // Use xMalloc to create aligned buffers.
  Pel* src0 = ( Pel* )xMalloc( Pel, buf_size );
  Pel* src1 = ( Pel* )xMalloc( Pel, buf_size );
  Pel* dest_ref = ( Pel* )xMalloc( Pel, buf_size );
  Pel* dest_opt = ( Pel* )xMalloc( Pel, buf_size );

  bool passed = true;

  for( unsigned bd : { 8, 10 } )
  {
    ClpRng clpRng{ ( int )bd };
    InputGenerator<Pel> src0_gen{ bd, /*is_signed=*/false };
    // src1 holds signed residuals, use a wider range to exercise reconstruction clipping.
    InputGenerator<Pel> src1_gen{ bd + 2, /*is_signed=*/true };

    for( int size : { 4, 8, 16, 32, 48, 64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384 } )
    {
      std::ostringstream sstm_test;
      sstm_test << "PelBufferOps::reco" << " bd=" << bd << " size=" << size;
      std::cout << "Testing " << sstm_test.str() << std::endl;

      for( unsigned n = 0; n < num_cases; n++ )
      {
        std::generate( src0, src0 + buf_size, src0_gen );
        std::generate( src1, src1 + buf_size, src1_gen );

        ref->reco( src0, src1, dest_ref, size, clpRng );
        opt->reco( src0, src1, dest_opt, size, clpRng );

        passed = compare_values_1d( sstm_test.str(), dest_ref, dest_opt, size ) && passed;
      }
    }
  }

  xFree( src0 );
  xFree( src1 );
  xFree( dest_ref );
  xFree( dest_opt );

  return passed;
}

// reco4, reco8, copyClip4 and copyClip8 with any Pel values (the SIMD versions saturate the sum, which keeps C's clip
// result) for the widths AreaBuf::reconstruct and copyClip pass them (multiples of 8 to the 8 versions, other multiples
// of 4 to the 4 versions), heights 1 to 64, padded strides, bit depths 8 to 12, also in place (dest = src0); the whole
// destination is compared, so that writes beyond the block and samples left out are found
static bool check_recoCopyClip4And8( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::reco4, reco8, copyClip4, copyClip8\n" );
  DimensionGenerator rng;
  auto anyPel = []()
  {
    const int r = rand() & 15;   // the extremes one time in eight
    return Pel( r == 0 ? -32768 : r == 1 ? 32767 : int( ( unsigned( rand() ) << 8 ) ^ unsigned( rand() ) ) );
  };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int    width   = rng.getOneOf<int>( { 4, 12, 20, 28, 8, 16, 24, 32, 64 } );
    const int    height  = rng.get( 1, 64 );
    const int    stride  = width + rng.get( 0, 9 );
    const bool   inPlace = rng.get( 0, 3 ) == 0;
    const ClpRng clpRng{ int( rng.getOneOf<unsigned>( { 8, 10, 12 } ) ) };
    std::vector<Pel> src0( stride * height ), src1( stride * height );
    std::generate( src0.begin(), src0.end(), anyPel );
    std::generate( src1.begin(), src1.end(), anyPel );
    std::vector<Pel> dstRef = inPlace ? src0 : std::vector<Pel>( stride * height, 0x5a5a );
    std::vector<Pel> dstOpt = dstRef;
    const Pel* src0Ref = inPlace ? dstRef.data() : src0.data();
    const Pel* src0Opt = inPlace ? dstOpt.data() : src0.data();

    std::ostringstream sstm;
    sstm << " " << width << "x" << height << " stride=" << stride << " bd=" << clpRng.bd << " inPlace=" << inPlace;
    const auto reco     = ( width & 7 ) ? &PelBufferOps::reco4 : &PelBufferOps::reco8;
    const auto copyClip = ( width & 7 ) ? &PelBufferOps::copyClip4 : &PelBufferOps::copyClip8;
    ( ref->*reco )( src0Ref, stride, src1.data(), stride, dstRef.data(), stride, width, height, clpRng );
    ( opt->*reco )( src0Opt, stride, src1.data(), stride, dstOpt.data(), stride, width, height, clpRng );
    bool ok = compare_values_1d( "reco" + sstm.str(), dstRef.data(), dstOpt.data(), stride * height );

    ( ref->*copyClip )( src1.data(), stride, dstRef.data(), stride, width, height, clpRng );
    ( opt->*copyClip )( src1.data(), stride, dstOpt.data(), stride, width, height, clpRng );
    ok = ok && compare_values_1d( "copyClip" + sstm.str(), dstRef.data(), dstOpt.data(), stride * height );
    if( !ok )
    {
      return false;
    }
  }
  return true;
}

// weightCiip, roundGeo and roundIntVector at the sizes the callers pass, on inputs inside every SIMD kernel's domain:
// Pel values of the bit depth for weightCiip (SSE averages unsigned), src + offset within int16 for roundGeo (SSE adds
// with saturation). roundIntVector has no C pointer: it is checked against roundAffineMv and Clip3, the path
// InterPrediction takes without it.
static bool check_ciipGeoDmv( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::weightCiip, roundGeo, roundIntVector\n" );
  DimensionGenerator rng;
  auto anyPel = []()
  {
    const int r = rand() & 15;   // the extremes one time in eight
    return r == 0 ? -32768 : r == 1 ? 32767 : int( Pel( ( unsigned( rand() ) << 8 ) ^ unsigned( rand() ) ) );
  };
  auto predPel = []( int bd )
  {
    const int r = rand() & 15;
    return Pel( r == 0 ? 0 : r == 1 ? ( 1 << bd ) - 1 : rand() & ( ( 1 << bd ) - 1 ) );
  };
  alignas( 32 ) Pel src[4096];
  alignas( 32 ) Pel dstRef[4096];
  alignas( 32 ) Pel dstOpt[4096];

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const ClpRng clpRng{ int( rng.getOneOf<unsigned>( { 8, 10, 12 } ) ) };
    const int    numSamples = 16 * rng.get( 1, 256 );
    const int    numIntra   = rng.get( 0, 2 );
    std::ostringstream sstm;
    sstm << " numSamples=" << numSamples << " bd=" << clpRng.bd << " numIntra=" << numIntra;

    for( int n = 0; n < numSamples; n++ )
    {
      src[n]    = predPel( clpRng.bd );
      dstRef[n] = predPel( clpRng.bd );
      dstOpt[n] = dstRef[n];
    }
    ref->weightCiip( dstRef, src, numSamples, numIntra );
    opt->weightCiip( dstOpt, src, numSamples, numIntra );
    bool ok = compare_values_1d( "weightCiip" + sstm.str(), dstRef, dstOpt, numSamples );

    // the encoder's rshift and offset (EncCu)
    const unsigned rshift = std::max( 2, IF_INTERNAL_PREC - clpRng.bd );
    const int      offset = ( 1 << ( rshift - 1 ) ) + IF_INTERNAL_OFFS;
    for( int n = 0; n < numSamples; n++ )
    {
      src[n] = Pel( std::min( anyPel(), 32767 - offset ) );
    }
    ref->roundGeo( src, dstRef, numSamples, rshift, offset, clpRng );
    opt->roundGeo( src, dstOpt, numSamples, rshift, offset, clpRng );
    ok = ok && compare_values_1d( "roundGeo" + sstm.str(), dstRef, dstOpt, numSamples );

    if( opt->roundIntVector )
    {
      const int size     = 16 * rng.get( 1, 2 );
      const int nShift   = rng.get( 1, 12 );
      const int dmvLimit = rng.get( 1, 1000 );
      int vRef[32], vOpt[32];
      for( int k = 0; k < size; k++ )
      {
        // |v| < 2^28 (C's rounding offset must not overflow): the extremes one time in eight, exact halves (rounded
        // toward 0, so the direction depends on the sign) one time in four
        const int r    = rand() & 15;
        const int half = ( 2 * ( rand() & 63 ) + 1 ) << ( nShift - 1 );
        vRef[k] = r == 0 ? -( 1 << 28 ) : r == 1 ? ( 1 << 28 ) - 1 : r < 4 ? half : r < 6 ? -half
                : int( ( ( unsigned( rand() ) << 15 ) ^ unsigned( rand() ) ) & ( ( 1u << 29 ) - 1 ) ) - ( 1 << 28 );
        vOpt[k] = vRef[k];
        int unused = 0;
        roundAffineMv( vRef[k], unused, nShift );
        vRef[k] = Clip3( -dmvLimit, dmvLimit, vRef[k] );
      }
      opt->roundIntVector( vOpt, size, nShift, dmvLimit );
      ok = ok && compare_values_1d( "roundIntVector size=" + std::to_string( size ) + " nShift=" + std::to_string( nShift )
                                      + " limit=" + std::to_string( dmvLimit ), vRef, vOpt, size );
    }
    if( !ok )
    {
      return false;
    }
  }
  return true;
}

// The plane checksum of the decoded picture hash SEI: widths and heights beyond 256, where the high bytes of the
// positions enter the mask, any Pel values (the arithmetic shift of negative values) and both sample sizes.
static bool check_pictureChecksum( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::pictureChecksum\n" );
  DimensionGenerator rng;
  auto anyPel = []() { return Pel( ( rand() << 8 ) ^ rand() ); };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const bool tall   = i % 4 == 0;
    const int  width  = tall ? rng.get( 1, 40 ) : rng.get( 1, 600 );
    const int  height = tall ? rng.get( 250, 600 ) : rng.get( 1, 20 );
    const int  stride = width + rng.get( 0, 16 );
    std::vector<Pel> plane( stride * height );
    std::generate( plane.begin(), plane.end(), anyPel );

    for( bool twoBytes : { false, true } )
    {
      std::ostringstream sstm;
      sstm << "pictureChecksum " << width << "x" << height << " stride=" << stride << " twoBytes=" << twoBytes;
      if( !compare_value( sstm.str(), ref->pictureChecksum( plane.data(), stride, width, height, twoBytes ),
                                      opt->pictureChecksum( plane.data(), stride, width, height, twoBytes ) ) )
      {
        return false;
      }
    }
  }
  return true;
}

// reco2, sub2 and copyClip2 on blocks 2 wide with any Pel values (the SIMD versions equal C for all of them), heights
// 1 to 64 and padded strides; the whole destination is compared, so that writes beyond the block are found
static bool check_width2Ops( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::reco2, sub2, copyClip2\n" );
  DimensionGenerator rng;
  auto anyPel = []() { return Pel( ( rand() << 8 ) ^ rand() ); };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int    height = rng.get( 1, 64 );
    const int    stride = 2 + rng.get( 0, 6 );
    const ClpRng clpRng{ int( rng.getOneOf<unsigned>( { 8, 10 } ) ) };
    std::vector<Pel> src0( stride * height ), src1( stride * height );
    std::generate( src0.begin(), src0.end(), anyPel );
    std::generate( src1.begin(), src1.end(), anyPel );
    std::vector<Pel> dstRef( stride * height, 0x5a5a ), dstOpt( stride * height, 0x5a5a );

    std::ostringstream sstm;
    sstm << " 2x" << height << " stride=" << stride << " bd=" << clpRng.bd;

    ref->reco2( src0.data(), stride, src1.data(), stride, dstRef.data(), stride, 2, height, clpRng );
    opt->reco2( src0.data(), stride, src1.data(), stride, dstOpt.data(), stride, 2, height, clpRng );
    bool ok = compare_values_1d( "reco2" + sstm.str(), dstRef.data(), dstOpt.data(), stride * height );

    ref->sub2( src0.data(), stride, src1.data(), stride, dstRef.data(), stride, 2, height );
    opt->sub2( src0.data(), stride, src1.data(), stride, dstOpt.data(), stride, 2, height );
    ok = ok && compare_values_1d( "sub2" + sstm.str(), dstRef.data(), dstOpt.data(), stride * height );

    ref->copyClip2( src0.data(), stride, dstRef.data(), stride, 2, height, clpRng );
    opt->copyClip2( src0.data(), stride, dstOpt.data(), stride, 2, height, clpRng );
    ok = ok && compare_values_1d( "copyClip2" + sstm.str(), dstRef.data(), dstOpt.data(), stride * height );
    if( !ok )
    {
      return false;
    }
  }
  return true;
}

// sub4 serves the widths that are a multiple of 4 but not of 8 (PelBuf::subtract), so 12, 20, ... as well as 4.
static bool check_sub4( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::sub4\n" );
  DimensionGenerator rng;
  auto anyPel = []() { return Pel( ( rand() << 8 ) ^ rand() ); };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int width  = 4 + 8 * rng.get( 0, 7 );
    const int height = rng.get( 1, 16 );
    const int stride = width + rng.get( 0, 8 );
    std::vector<Pel> src0( stride * height ), src1( stride * height );
    std::generate( src0.begin(), src0.end(), anyPel );
    std::generate( src1.begin(), src1.end(), anyPel );
    std::vector<Pel> dstRef( stride * height, 0x5a5a ), dstOpt( stride * height, 0x5a5a );

    ref->sub4( src0.data(), stride, src1.data(), stride, dstRef.data(), stride, width, height );
    opt->sub4( src0.data(), stride, src1.data(), stride, dstOpt.data(), stride, width, height );
    std::ostringstream sstm;
    sstm << "sub4 " << width << "x" << height << " stride=" << stride;
    if( !compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), stride * height ) )
    {
      return false;
    }
  }
  return true;
}

// sub8 with any Pel values (the SIMD versions wrap around like C) for the widths AreaBuf::subtract passes it (multiples of
// 8); the whole destination is compared, so that writes beyond the block are found
static bool check_sub8( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::sub8\n" );
  DimensionGenerator rng;
  auto anyPel = []() { return Pel( ( rand() << 8 ) ^ rand() ); };
  static constexpr int maxStride = 128 + 16, maxHeight = 64;
  Pel* src0 = ( Pel* ) xMalloc( Pel, maxStride * maxHeight );
  Pel* src1 = ( Pel* ) xMalloc( Pel, maxStride * maxHeight );

  bool ok = true;
  for( unsigned i = 0; ok && i < num_cases; i++ )
  {
    const int width      = rng.getOneOf<int>( { 8, 16, 24, 32, 48, 64, 128 } );
    const int height     = rng.get( 1, maxHeight );
    const int src0Stride = ( ( width + 7 ) & ~7 ) + 8 * rng.get( 0, 2 );
    const int src1Stride = ( ( width + 7 ) & ~7 ) + 8 * rng.get( 0, 2 );
    const int dstStride  = width + rng.get( 0, 9 );
    std::generate( src0, src0 + src0Stride * height, anyPel );
    std::generate( src1, src1 + src1Stride * height, anyPel );
    std::vector<Pel> dstRef( dstStride * height, 0x5a5a ), dstOpt( dstStride * height, 0x5a5a );

    ref->sub8( src0, src0Stride, src1, src1Stride, dstRef.data(), dstStride, width, height );
    opt->sub8( src0, src0Stride, src1, src1Stride, dstOpt.data(), dstStride, width, height );

    std::ostringstream sstm;
    sstm << "sub8 " << width << "x" << height << " strides=" << src0Stride << "," << src1Stride << "," << dstStride;
    ok = compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), dstStride * height );
  }

  xFree( src0 );
  xFree( src1 );
  return ok;
}

// Block statistics: sumSquaredError, sum and sumAndSumSquares over random sizes and strides; sample values up to
// 15 bit (the documented range of the SIMD sums of squares) plus one case of differences of -32768, and signed 16-bit
// values for the sums.
static bool check_blockStatistics( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::sumSquaredError, sum, sumAndSumSquares\n" );
  DimensionGenerator rng;
  InputGenerator<Pel> pixels{ 15, /*is_signed=*/false };
  // any Pel value (RAND_MAX may be only 2^15 - 1)
  auto anyPel = []() { return Pel( ( rand() << 8 ) ^ rand() ); };
  MinMaxGenerator<Pel> extremePixels{ 15, /*is_signed=*/false };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    // half of the cases are up to 8 wide, where the SIMD versions pack several rows per vector or use C
    const int width  = i % 2 ? rng.get( 1, 160 ) : rng.get( 1, 8 );
    const int height = rng.get( 1, 70 );
    const int stride = width + rng.get( 0, 40 );
    std::vector<Pel> a( stride * height ), b( stride * height );
    if( i % 3 == 2 )
    {
      std::generate( a.begin(), a.end(), extremePixels );
      std::generate( b.begin(), b.end(), extremePixels );
    }
    else
    {
      std::generate( a.begin(), a.end(), pixels );
      std::generate( b.begin(), b.end(), pixels );
    }

    std::ostringstream sstm;
    sstm << "w=" << width << " h=" << height << " stride=" << stride;

    bool ok = compare_value( "sumSquaredError " + sstm.str(), ref->sumSquaredError( a.data(), stride, b.data(), stride, width, height ),
                                                              opt->sumSquaredError( a.data(), stride, b.data(), stride, width, height ) );

    int64_t sumRef = 0, sumSqRef = 0, sumOpt = 0, sumSqOpt = 0;
    ref->sumAndSumSquares( a.data(), stride, width, height, sumRef, sumSqRef );
    opt->sumAndSumSquares( a.data(), stride, width, height, sumOpt, sumSqOpt );
    ok = ok && compare_value( "sumAndSumSquares sum " + sstm.str(), sumRef, sumOpt )
            && compare_value( "sumAndSumSquares squares " + sstm.str(), sumSqRef, sumSqOpt );

    // differences of -32768, whose two squares fill a 32-bit lane up to 2^31
    std::generate( a.begin(), a.end(), []() { return Pel( rand() & 1 ? INT16_MIN : 0 ); } );
    std::fill( b.begin(), b.end(), Pel( 0 ) );
    ok = ok && compare_value( "sumSquaredError -32768 " + sstm.str(), ref->sumSquaredError( a.data(), stride, b.data(), stride, width, height ),
                                                                      opt->sumSquaredError( a.data(), stride, b.data(), stride, width, height ) );

    // the plain sum is exact for any Pel
    std::generate( a.begin(), a.end(), anyPel );
    ok = ok && compare_value( "sum " + sstm.str(), ref->sum( a.data(), stride, width, height ), opt->sum( a.data(), stride, width, height ) );
    if( !ok )
    {
      return false;
    }
  }
  return true;
}

// sumSquaredErrorParts against sumSquaredError of each part, in the shapes of xCalcMinDistSbt; 10-bit samples, and the
// extremes of 12 bits, where a part of 16 x 16 samples nearly fills its 32 bits
static bool check_sumSquaredErrorParts( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::sumSquaredErrorParts\n" );
  static const int shapes[][2] = { { 16, 4 }, { 8, 4 }, { 4, 4 }, { 2, 4 }, { 4, 2 }, { 2, 2 }, { 4, 1 }, { 2, 1 } };
  DimensionGenerator rng;
  InputGenerator<Pel> pixels{ 10, /*is_signed=*/false };
  MinMaxGenerator<Pel> extremePixels{ 12, /*is_signed=*/false };

  for( unsigned c = 0; c < num_cases; c++ )
  {
    for( const auto& shape : shapes )
    {
      const int lengthX = shape[0];
      const int numX    = shape[1];
      const int lengthY = 2 << rng.get( 0, 3 );
      const int numY    = 1 << rng.get( 0, 2 );
      const int stride  = lengthX * numX + rng.get( 0, 40 );
      std::vector<Pel> a( stride * lengthY * numY ), b( stride * lengthY * numY );
      if( c % 3 == 2 )
      {
        std::generate( a.begin(), a.end(), extremePixels );
        std::generate( b.begin(), b.end(), extremePixels );
      }
      else
      {
        std::generate( a.begin(), a.end(), pixels );
        std::generate( b.begin(), b.end(), pixels );
      }

      uint32_t sums[4][4];
      opt->sumSquaredErrorParts( a.data(), stride, b.data(), stride, lengthX, lengthY, numX, numY, sums );

      for( int j = 0; j < numY; j++ )
      {
        for( int i = 0; i < numX; i++ )
        {
          std::ostringstream sstm;
          sstm << "sumSquaredErrorParts lengthX=" << lengthX << " numX=" << numX << " lengthY=" << lengthY << " numY=" << numY << " part " << j << " " << i;
          const int offset = j * lengthY * stride + i * lengthX;
          if( !compare_value( sstm.str(), ref->sumSquaredError( &a[offset], stride, &b[offset], stride, lengthX, lengthY ), uint64_t( sums[j][i] ) ) )
          {
            return false;
          }
        }
      }
    }
  }
  return true;
}

// padHorizontal: the whole buffer is compared, so writes outside the margins are caught as well
static bool check_padHorizontal( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::padHorizontal\n" );
  DimensionGenerator rng;
  InputGenerator<Pel> pixels{ 10, /*is_signed=*/false };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int width       = rng.get( 1, 128 );
    const int height      = rng.get( 1, 20 );
    const int marginLeft  = rng.get( 0, 160 );
    const int marginRight = rng.get( 0, 160 );
    const int stride      = marginLeft + width + marginRight + rng.get( 0, 8 );
    std::vector<Pel> bufRef( stride * height );
    std::generate( bufRef.begin(), bufRef.end(), pixels );
    std::vector<Pel> bufOpt( bufRef );

    ref->padHorizontal( bufRef.data() + marginLeft, stride, width, height, marginLeft, marginRight );
    opt->padHorizontal( bufOpt.data() + marginLeft, stride, width, height, marginLeft, marginRight );

    std::ostringstream sstm;
    sstm << "padHorizontal w=" << width << " h=" << height << " margins=" << marginLeft << "," << marginRight;
    if( !compare_values_1d( sstm.str(), bufRef.data(), bufOpt.data(), stride * height ) )
    {
      return false;
    }
  }
  return true;
}

static bool check_downsample2x2( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::downsample2x2\n" );
  DimensionGenerator rng;
  auto anyPel = []() { return Pel( ( rand() << 8 ) ^ rand() ); };
  MinMaxGenerator<Pel> extremes{ 16, /*is_signed=*/true };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int dstWidth  = rng.get( 1, 100 );
    const int dstHeight = rng.get( 1, 20 );
    const int srcStride = 2 * dstWidth + rng.get( 0, 16 );
    const int dstStride = dstWidth + rng.get( 0, 16 );
    std::vector<Pel> src( srcStride * 2 * dstHeight );
    if( i & 1 )
    {
      std::generate( src.begin(), src.end(), extremes );
    }
    else
    {
      std::generate( src.begin(), src.end(), anyPel );
    }
    std::vector<Pel> dstRef( dstStride * dstHeight, 0x5a5a ), dstOpt( dstStride * dstHeight, 0x5a5a );

    ref->downsample2x2( src.data(), srcStride, dstRef.data(), dstStride, dstWidth, dstHeight );
    opt->downsample2x2( src.data(), srcStride, dstOpt.data(), dstStride, dstWidth, dstHeight );

    std::ostringstream sstm;
    sstm << "downsample2x2 " << dstWidth << "x" << dstHeight;
    if( !compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), dstStride * dstHeight ) )
    {
      return false;
    }
  }
  return true;
}

// MIP matrix multiply: the three sizes, transposed or not, 10- and 12-bit, with the input range of
// MatrixIntraPrediction (boundary differences, |input| < 2^bitDepth) and weights below 128 like the MIP matrices.
static bool check_mipMatrixMul( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::mipMatrixMul_4_4, mipMatrixMul_8_4, mipMatrixMul_8_8\n" );
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int  bitDepth  = rng.getOneOf<int>( { 10, 12 } );
    const int  sizeId    = int( rng.get( 0, 2 ) );
    const bool transpose = rng.get( 0, 1 ) != 0;
    const int  inputSize = sizeId ? 8 : 4;
    const int  outSize   = sizeId == 2 ? 8 : 4;
    InputGenerator<Pel> inputs{ unsigned( bitDepth + 1 ), /*is_signed=*/true };

    alignas( 32 ) Pel     input[8];
    alignas( 32 ) uint8_t weight[64 * 8];
    alignas( 32 ) Pel     resRef[64];
    alignas( 32 ) Pel     resOpt[64];
    std::generate( input, input + inputSize, inputs );
    std::generate( weight, weight + inputSize * outSize * outSize, [] { return uint8_t( rand() & 127 ); } );
    const int maxVal      = ( 1 << bitDepth ) - 1;
    const int inputOffset = int( rng.get( 0, unsigned( maxVal ) ) );

    auto mul = []( PelBufferOps* ops, const int sizeId )
    { return sizeId == 0 ? ops->mipMatrixMul_4_4 : sizeId == 1 ? ops->mipMatrixMul_8_4 : ops->mipMatrixMul_8_8; };
    mul( ref, sizeId )( resRef, input, weight, maxVal, inputOffset, transpose );
    mul( opt, sizeId )( resOpt, input, weight, maxVal, inputOffset, transpose );

    std::ostringstream sstm;
    sstm << "mipMatrixMul_" << inputSize << "_" << outSize << " transpose=" << transpose << " bitDepth=" << bitDepth;
    if( !compare_values_1d( sstm.str(), resRef, resOpt, outSize * outSize ) )
    {
      return false;
    }
  }
  return true;
}

// MIP upsampling: all reduced sizes and factors, 12-bit samples (the documented range of the SIMD version). The
// vertical pass is also run in place, with its source rows inside the destination as in MatrixIntraPrediction::predBlock.
static bool check_mipUpsampling( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::mipUpsampleHor, mipUpsampleVer\n" );
  DimensionGenerator rng;
  InputGenerator<Pel> samples{ 12, /*is_signed=*/false };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const SizeType predSize   = rng.getOneOf<SizeType>( { 4, 8 } );
    const unsigned log2Factor = rng.get( 1, 3 );
    const SizeType factor     = 1 << log2Factor;
    // every fourth case alternates 0 and 4095: the steepest ramps, both signs
    auto extremes = [i]( std::vector<Pel>& v )
    {
      if( i % 4 == 0 )
      {
        for( size_t k = 0; k < v.size(); k++ )
        {
          v[k] = ( k & 1 ) ? 4095 : 0;
        }
      }
    };

    // horizontal
    {
      const SizeType dstStride = predSize * factor + rng.get( 0, 16 );
      const SizeType bndryStep = rng.get( 1, 4 );
      std::vector<Pel> src( predSize * predSize ), bndry( bndryStep * predSize );
      std::generate( src.begin(), src.end(), samples );
      std::generate( bndry.begin(), bndry.end(), samples );
      extremes( src );
      extremes( bndry );
      std::vector<Pel> dstRef( dstStride * predSize, 0x5a5a ), dstOpt( dstStride * predSize, 0x5a5a );
      ref->mipUpsampleHor( dstRef.data(), src.data(), bndry.data(), dstStride, bndryStep, predSize, log2Factor );
      opt->mipUpsampleHor( dstOpt.data(), src.data(), bndry.data(), dstStride, bndryStep, predSize, log2Factor );

      std::ostringstream sstm;
      sstm << "mipUpsampleHor predSize=" << predSize << " factor=" << factor << " dstStride=" << dstStride;
      if( !compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), dstStride * predSize ) )
      {
        return false;
      }
    }

    // vertical, from a separate source and in place
    for( bool inPlace : { false, true } )
    {
      const SizeType outWidth  = rng.getOneOf<SizeType>( { 4, 8, 16, 32, 64 } );
      const SizeType outHeight = predSize * factor;
      std::vector<Pel> bndry( outWidth ), src( outWidth * outHeight );
      std::generate( bndry.begin(), bndry.end(), samples );
      std::generate( src.begin(), src.end(), samples );
      std::vector<Pel> dstRef( outWidth * outHeight ), dstOpt( outWidth * outHeight );
      std::generate( dstRef.begin(), dstRef.end(), samples );
      extremes( bndry );
      extremes( src );
      extremes( dstRef );
      dstOpt = dstRef;

      // in place: the source rows are the output rows k * factor + factor - 1
      const SizeType srcStep = inPlace ? outWidth * factor : outWidth;
      const Pel* srcRef = inPlace ? dstRef.data() + ( factor - 1 ) * outWidth : src.data();
      const Pel* srcOpt = inPlace ? dstOpt.data() + ( factor - 1 ) * outWidth : src.data();
      ref->mipUpsampleVer( dstRef.data(), srcRef, bndry.data(), outWidth, srcStep, predSize, log2Factor );
      opt->mipUpsampleVer( dstOpt.data(), srcOpt, bndry.data(), outWidth, srcStep, predSize, log2Factor );

      std::ostringstream sstm;
      sstm << "mipUpsampleVer inHeight=" << predSize << " factor=" << factor << " outWidth=" << outWidth << ( inPlace ? " in place" : "" );
      if( !compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), outWidth * outHeight ) )
      {
        return false;
      }
    }
  }
  return true;
}

// CCLM's linear model (linTf4 / linTf8): random scale, shift and offset, with and without the clip, widths in steps
// of 4 and 8. With the clip any 16-bit sample; without it the C code truncates the result to 16 bits where the SIMD
// code saturates, so there the samples are small enough for every result to fit.
static bool check_linTf( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::linTf4 / linTf8\n" );
  DimensionGenerator rng;
  auto anyPel   = []() { return Pel( ( rand() << 8 ) ^ rand() ); };
  auto smallPel = []() { return Pel( rand() % 2048 - 1024 ); };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const bool     useLinTf8 = i & 1;
    const int      width     = useLinTf8 ? 8 * rng.get( 1, 16 ) : 4 * rng.get( 1, 32 );
    const int      height    = rng.get( 1, 16 );
    const int      stride    = width + rng.get( 0, 8 );
    const int      scale     = int( rng.get( 0, 32 ) ) - 16;
    const unsigned shift     = rng.get( 0, 16 );
    const bool     bClip     = rng.get( 0, 1 );
    const int      bitDepth  = rng.getOneOf<int>( { 8, 10, 12 } );
    const ClpRng   clpRng{ bitDepth };
    const int      offset    = int( rng.get( 0, 2u << bitDepth ) ) - ( 1 << bitDepth );

    std::vector<Pel> src( stride * height );
    if( bClip )
    {
      std::generate( src.begin(), src.end(), anyPel );
    }
    else
    {
      std::generate( src.begin(), src.end(), smallPel );
    }
    std::vector<Pel> dstRef( stride * height, 0x5a5a ), dstOpt( stride * height, 0x5a5a );

    if( useLinTf8 )
    {
      ref->linTf8( src.data(), stride, dstRef.data(), stride, width, height, scale, shift, offset, clpRng, bClip );
      opt->linTf8( src.data(), stride, dstOpt.data(), stride, width, height, scale, shift, offset, clpRng, bClip );
    }
    else
    {
      ref->linTf4( src.data(), stride, dstRef.data(), stride, width, height, scale, shift, offset, clpRng, bClip );
      opt->linTf4( src.data(), stride, dstOpt.data(), stride, width, height, scale, shift, offset, clpRng, bClip );
    }

    std::ostringstream sstm;
    sstm << ( useLinTf8 ? "linTf8 " : "linTf4 " ) << width << "x" << height << " scale=" << scale << " shift=" << shift
         << " offset=" << offset << " bClip=" << bClip;
    if( !compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), stride * height ) )
    {
      return false;
    }
  }
  return true;
}

// High-pass correlation of the joint Cb-Cr sign decision: random sizes and strides, 10-bit samples (the SIMD range)
// and 12-bit samples (the C fallback); the 3x3 filter reads one sample around the block.
static bool check_highPassCorrelation( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::highPassCorrelation\n" );
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int bitDepth = i & 1 ? 12 : 10;
    InputGenerator<Pel> pixels{ unsigned( bitDepth ), /*is_signed=*/false };
    const int width  = rng.get( 1, 100 );
    const int height = rng.get( 1, 20 );
    const int stride = width + 2 + rng.get( 0, 16 );
    std::vector<Pel> cb( stride * ( height + 2 ) ), cr( stride * ( height + 2 ) );
    std::generate( cb.begin(), cb.end(), pixels );
    std::generate( cr.begin(), cr.end(), pixels );

    const Pel* pCb = cb.data() + stride + 1;
    const Pel* pCr = cr.data() + stride + 1;
    std::ostringstream sstm;
    sstm << "highPassCorrelation " << width << "x" << height << " bitDepth=" << bitDepth;
    if( !compare_value( sstm.str(), ref->highPassCorrelation( pCb, stride, pCr, stride, width, height, bitDepth ),
                                    opt->highPassCorrelation( pCb, stride, pCr, stride, width, height, bitDepth ) ) )
    {
      return false;
    }
  }
  return true;
}

// 4x4 block statistics of the screen content detection: random block counts and strides, 10-bit samples (the SIMD
// range, including extreme values) and 12-bit samples (the C fallback).
static bool check_blockStats4x4( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::blockStats4x4\n" );
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int bitDepth  = i % 3 == 2 ? 12 : 10;
    InputGenerator<Pel> pixels{ unsigned( bitDepth ), /*is_signed=*/false };
    MinMaxGenerator<Pel> extremes{ unsigned( bitDepth ), /*is_signed=*/false };
    const int numBlocks = rng.get( 1, 64 );
    const int stride    = 4 * numBlocks + rng.get( 0, 16 );
    std::vector<Pel> src( 4 * stride );
    if( i % 3 == 1 )
    {
      std::generate( src.begin(), src.end(), extremes );
    }
    else
    {
      std::generate( src.begin(), src.end(), pixels );
    }

    std::vector<int> sumRef( numBlocks + 1, -1 ), devRef( numBlocks + 1, -1 ), sumOpt( numBlocks + 1, -1 ), devOpt( numBlocks + 1, -1 );
    ref->blockStats4x4( src.data(), stride, numBlocks, bitDepth, sumRef.data(), devRef.data() );
    opt->blockStats4x4( src.data(), stride, numBlocks, bitDepth, sumOpt.data(), devOpt.data() );

    std::ostringstream sstm;
    sstm << "blockStats4x4 numBlocks=" << numBlocks << " bitDepth=" << bitDepth;
    if( !compare_values_1d( sstm.str() + " sum", sumRef.data(), sumOpt.data(), numBlocks + 1 )
     || !compare_values_1d( sstm.str() + " absDev", devRef.data(), devOpt.data(), numBlocks + 1 ) )
    {
      return false;
    }
  }
  return true;
}

// Directional gradient sums of the CU split decision: square and non-square sizes 2 ... 128 (the SIMD version starts
// at width 16), random strides, 10-bit and 15-bit samples.
static bool check_absGradientSums( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::absGradientSums\n" );
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; i++ )
  {
    InputGenerator<Pel> pixels{ i & 1 ? 15u : 10u, /*is_signed=*/false };
    const int width  = rng.get( 2, 128 );
    const int height = rng.get( 2, 128 );
    const int stride = width + rng.get( 0, 16 );
    std::vector<Pel> src( stride * height );
    std::generate( src.begin(), src.end(), pixels );

    int sumsRef[4], sumsOpt[4];
    ref->absGradientSums( src.data(), stride, width, height, sumsRef );
    opt->absGradientSums( src.data(), stride, width, height, sumsOpt );

    std::ostringstream sstm;
    sstm << "absGradientSums " << width << "x" << height;
    if( !compare_values_1d( sstm.str(), sumsRef, sumsOpt, 4 ) )
    {
      return false;
    }
  }
  return true;
}

// Sum of absolute deviations from a value: random sizes, strides, 10-bit and 15-bit samples and values
static bool check_sumAbsDeviation( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::sumAbsDeviation\n" );
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const unsigned bits = i & 1 ? 15 : 10;
    InputGenerator<Pel> pixels{ bits, /*is_signed=*/false };
    const int width  = rng.get( 1, 128 );
    const int height = rng.get( 1, 64 );
    const int stride = width + rng.get( 0, 16 );
    const int value  = pixels();
    std::vector<Pel> src( stride * height );
    std::generate( src.begin(), src.end(), pixels );

    std::ostringstream sstm;
    sstm << "sumAbsDeviation " << width << "x" << height << " value=" << value;
    if( !compare_value( sstm.str(), ref->sumAbsDeviation( src.data(), stride, width, height, value ),
                                    opt->sumAbsDeviation( src.data(), stride, width, height, value ) ) )
    {
      return false;
    }
  }
  return true;
}

// QPA visual activity sums (BitAllocation.cpp): HD kernels at any width from 9, the downsampled (UHD) ones at the
// widths the encoder passes, a CTU plus two guard columns on one or both sides (the x86 kernels differ from the C
// cores at some other widths), 8- and 10-bit samples and 10-bit extremes. The kernels read up to two rows above the
// block and one column right of it.
// HDHighPass is not compared: its SIMD kernels add the columns in pairs before rounding (BufferX86.h).
static bool check_qpaActivity( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps QPA activity (AvgHighPass, HDHighPass2, AvgHighPassWithDownsampling*)\n" );
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int  bitDepth  = i & 1 ? 10 : 8;
    const bool extremes  = ( i & 3 ) == 3;
    const int  maxSample = ( 1 << bitDepth ) - 1;
    const int  ctuWidth  = 8 * rng.get( 1, 16 );
    const int  hdWidth   = rng.get( 9, 140 );   // the HD kernels' SIMD equals the C at any width >= 9
    const int  uhdWidth  = ctuWidth + 2 * rng.get( 1, 2 );
    const int  height    = rng.get( 3, 70 );
    InputGenerator<Pel> pixels{ unsigned( bitDepth ), /*is_signed=*/false };

    // the picture and the two before it
    std::vector<Pel> pics[3];
    int              strides[3];
    const Pel*       blocks[3];
    for( int p = 0; p < 3; p++ )
    {
      strides[p] = std::max( hdWidth, uhdWidth ) + 1 + rng.get( 0, 16 );
      pics[p].resize( strides[p] * ( height + 2 ) );
      for( Pel& sample: pics[p] )
      {
        sample = extremes ? ( rand() & 1 ? maxSample : 0 ) : pixels();
      }
      blocks[p] = pics[p].data() + 2 * strides[p];
    }

    std::ostringstream sstm;
    sstm << " " << hdWidth << "/" << uhdWidth << "x" << height << " bitDepth=" << bitDepth << ( extremes ? " extremes" : "" );
    const std::string size = sstm.str();
    bool passed = compare_value( "AvgHighPass" + size, ref->AvgHighPass( hdWidth, height, blocks[0], strides[0] ),
                                                       opt->AvgHighPass( hdWidth, height, blocks[0], strides[0] ) );
    passed = passed && compare_value( "HDHighPass2" + size,
                                      ref->HDHighPass2( hdWidth, height, blocks[0], blocks[1], blocks[2], strides[0], strides[1], strides[2] ),
                                      opt->HDHighPass2( hdWidth, height, blocks[0], blocks[1], blocks[2], strides[0], strides[1], strides[2] ) );
    passed = passed && compare_value( "AvgHighPassWithDownsampling" + size,
                                      ref->AvgHighPassWithDownsampling( uhdWidth, height, blocks[0], strides[0] ),
                                      opt->AvgHighPassWithDownsampling( uhdWidth, height, blocks[0], strides[0] ) );
    passed = passed && compare_value( "AvgHighPassWithDownsamplingDiff1st" + size,
                                      ref->AvgHighPassWithDownsamplingDiff1st( uhdWidth, height, blocks[0], blocks[1], strides[0], strides[1] ),
                                      opt->AvgHighPassWithDownsamplingDiff1st( uhdWidth, height, blocks[0], blocks[1], strides[0], strides[1] ) );
    passed = passed && compare_value( "AvgHighPassWithDownsamplingDiff2nd" + size,
                                      ref->AvgHighPassWithDownsamplingDiff2nd( uhdWidth, height, blocks[0], blocks[1], blocks[2], strides[0], strides[1], strides[2] ),
                                      opt->AvgHighPassWithDownsamplingDiff2nd( uhdWidth, height, blocks[0], blocks[1], blocks[2], strides[0], strides[1], strides[2] ) );
    if( !passed )
    {
      return false;
    }
  }
  return true;
}

// Test supported SIMD counts; check destination guards against the sentinel,
// not just ref-vs-opt equality.
static bool check_copyClip( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::copyClip\n" );
  (void)num_cases;
  auto anyPel = []() { return Pel( ( rand() << 8 ) ^ rand() ); };
  const Pel sentinel = Pel( 0x5a5a );

  static const int sizes[] = { 0, 4, 8, 16, 24, 32, 40, 48, 56, 64,
                                120, 128, 136, 192, 248, 256 };
  static const int guard = 16;

  for( const unsigned bd : { 8u, 10u } )
  {
    const ClpRng clpRng{ int( bd ) };
    for( const int numSamples : sizes )
    {
      std::vector<Pel> src( numSamples );
      std::generate( src.begin(), src.end(), anyPel );
      std::vector<Pel> dstRef( numSamples + guard, sentinel ), dstOpt( numSamples + guard, sentinel );

      ref->copyClip( src.data(), dstRef.data(), numSamples, clpRng );
      opt->copyClip( src.data(), dstOpt.data(), numSamples, clpRng );

      std::ostringstream sstm;
      sstm << "copyClip N=" << numSamples << " bd=" << bd;
      if( !compare_values_1d( sstm.str(), dstRef.data(), dstOpt.data(), numSamples + guard ) )
      {
        return false;
      }
      for( int i = numSamples; i < numSamples + guard; i++ )
      {
        if( dstRef[i] != sentinel || dstOpt[i] != sentinel )
        {
          printf( "failed: %s guard sample %d was overwritten (ref=%d opt=%d)\n", sstm.str().c_str(), i, dstRef[i], dstOpt[i] );
          return false;
        }
      }
    }
  }
  return true;
}

// Test scalar counts unsupported by SIMD, including sentinel tail
// preservation; dstExpected is built independently of ref.
static bool check_copyClipScalarTail( PelBufferOps* ref, unsigned num_cases )
{
  printf( "Testing PelBufferOps::copyClip scalar tail handling\n" );
  (void)num_cases;
  auto anyPel = []() { return Pel( ( rand() << 8 ) ^ rand() ); };
  const Pel sentinel = Pel( 0x5a5a );

  static const int sizes[] = { 1, 2, 3, 5, 6, 7, 9, 10, 11, 12, 13, 14, 15,
                                17, 18, 19, 20, 23, 30, 31, 33, 63, 65, 127, 255 };
  static const int guard = 16;

  for( const unsigned bd : { 8u, 10u } )
  {
    const ClpRng clpRng{ int( bd ) };
    for( const int numSamples : sizes )
    {
      std::vector<Pel> src( numSamples );
      std::generate( src.begin(), src.end(), anyPel );
      std::vector<Pel> dstRef( numSamples + guard, sentinel ), dstExpected( numSamples + guard, sentinel );

      ref->copyClip( src.data(), dstRef.data(), numSamples, clpRng );
      for( int i = 0; i < numSamples; i++ )
      {
        dstExpected[i] = ClipPel( src[i], clpRng );
      }

      std::ostringstream sstm;
      sstm << "copyClip tail N=" << numSamples << " bd=" << bd;
      if( !compare_values_1d( sstm.str(), dstExpected.data(), dstRef.data(), numSamples + guard ) )
      {
        return false;
      }
    }
  }
  return true;
}

static bool check_geoSads( PelBufferOps* ref, PelBufferOps* opt, unsigned num_cases )
{
  printf( "Testing PelBufferOps::geoPrefixSums, geoRunSads\n" );
  DimensionGenerator rng;
  InputGenerator<Pel> g10{ 10, /*is_signed=*/false };

  std::vector<uint32_t> prefixRef( GEO_PREFIX_LANES * ( GEO_MAX_CU_SIZE + 1 ) * GEO_MAX_CU_SIZE ), prefixOpt( prefixRef.size() );
  std::vector<Pel> org( GEO_MAX_CU_SIZE * GEO_MAX_CU_SIZE ), preds( GEO_PREFIX_LANES * GEO_MAX_CU_SIZE * GEO_MAX_CU_SIZE );

  bool passed = true;
  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int width  = 8 << rng.get( 0, 3 );
    const int height = 8 << rng.get( 0, 3 );
    std::generate( org.begin(), org.end(), g10 );
    std::generate( preds.begin(), preds.end(), g10 );
    const Pel* lanes[GEO_PREFIX_LANES];
    for( int lane = 0; lane < GEO_PREFIX_LANES; lane++ )
    {
      lanes[lane] = preds.data() + lane * GEO_MAX_CU_SIZE * GEO_MAX_CU_SIZE;
    }
    // every lane may be unused: such lanes are left out of the comparison
    bool laneUsed[GEO_PREFIX_LANES];
    for( int lane = 0; lane < GEO_PREFIX_LANES; lane++ )
    {
      laneUsed[lane] = rng.get( 0, 3 ) != 0;
    }
    ref->geoPrefixSums( org.data(), GEO_MAX_CU_SIZE, lanes, GEO_MAX_CU_SIZE, width, height, laneUsed, prefixRef.data() );
    opt->geoPrefixSums( org.data(), GEO_MAX_CU_SIZE, lanes, GEO_MAX_CU_SIZE, width, height, laneUsed, prefixOpt.data() );

    uint8_t runStart[GEO_MAX_CU_SIZE], runEnd[GEO_MAX_CU_SIZE];
    for( int y = 0; y < height; y++ )
    {
      const int a = rng.get( 0, width ), b = rng.get( 0, width );
      runStart[y] = ( uint8_t ) std::min( a, b );
      runEnd[y]   = ( uint8_t ) std::max( a, b );
    }
    uint32_t sadRef[GEO_PREFIX_LANES], sadOpt[GEO_PREFIX_LANES];
    ref->geoRunSads( prefixRef.data(), runStart, runEnd, width, height, laneUsed, sadRef );
    opt->geoRunSads( prefixOpt.data(), runStart, runEnd, width, height, laneUsed, sadOpt );
    for( int lane = 0; lane < GEO_PREFIX_LANES; lane++ )
    {
      passed = ( !laneUsed[lane] || compare_value( "PelBufferOps::geoRunSads", sadRef[lane], sadOpt[lane] ) ) && passed;
    }
  }
  return passed;
}

static bool test_PelBufferOps()
{
  PelBufferOps ref;
  PelBufferOps opt;

  ref.initPelBufOps( /*enableOpt=*/false );
  opt.initPelBufOps( /*enableOpt=*/true  );

  // initPelBufOps() has to set up the object it is called on, else the checks below compare the C code with itself
  if( g_simdExtension != "SCALAR" && opt.addAvg == ref.addAvg )
  {
    printf( "failed: PelBufferOps::initPelBufOps did not install the SIMD functions in the object\n" );
    return false;
  }

  unsigned num_cases = NUM_CASES;
  bool passed = true;

  passed = check_addAvg( &ref, &opt, num_cases ) && passed;
  passed = check_reco( &ref, &opt, num_cases ) && passed;
  passed = check_recoCopyClip4And8( &ref, &opt, num_cases ) && passed;
  passed = check_ciipGeoDmv( &ref, &opt, num_cases ) && passed;
  passed = check_geoSads( &ref, &opt, num_cases ) && passed;
  passed = check_copyClip( &ref, &opt, num_cases ) && passed;
  passed = check_copyClipScalarTail( &ref, num_cases ) && passed;
  passed = check_width2Ops( &ref, &opt, num_cases ) && passed;
  passed = check_sub4( &ref, &opt, num_cases ) && passed;
  passed = check_sub8( &ref, &opt, num_cases ) && passed;
  passed = check_pictureChecksum( &ref, &opt, num_cases ) && passed;
  passed = check_blockStatistics( &ref, &opt, num_cases ) && passed;
  passed = check_sumSquaredErrorParts( &ref, &opt, num_cases ) && passed;
  passed = check_padHorizontal( &ref, &opt, num_cases ) && passed;
  passed = check_downsample2x2( &ref, &opt, num_cases ) && passed;
  passed = check_mipMatrixMul( &ref, &opt, num_cases ) && passed;
  passed = check_mipUpsampling( &ref, &opt, num_cases ) && passed;
  passed = check_linTf( &ref, &opt, num_cases ) && passed;
  passed = check_highPassCorrelation( &ref, &opt, num_cases ) && passed;
  passed = check_blockStats4x4( &ref, &opt, num_cases ) && passed;
  passed = check_absGradientSums( &ref, &opt, num_cases ) && passed;
  passed = check_sumAbsDeviation( &ref, &opt, num_cases ) && passed;
  passed = check_qpaActivity( &ref, &opt, num_cases ) && passed;

  return passed;
}
#endif // ENABLE_SIMD_OPT_BUFFER

#if ENABLE_SIMD_OPT_MCIF
// The last passes' clip coverage of check_filter, per filter and bit depth (8, 10): bit 0 set when an extremes case
// had an unclipped output below 0, bit 1 when one had an output above the maximum sample. check_filterClipCoverage
// requires both, so the kernels' clipping is compared in both directions.
template<int N, bool isVertical, bool isFirst, bool isLast>
static unsigned& filterClipHits( unsigned bd )
{
  static unsigned hits[2] = { 0, 0 };
  return hits[bd == 10];
}

template<int N, bool isVertical, bool isFirst, bool isLast>
static bool check_filterClipCoverage()
{
  static_assert( isLast, "only last passes clip" );
  bool passed = true;
  for( unsigned bd : { 8, 10 } )
  {
    if( filterClipHits<N, isVertical, isFirst, isLast>( bd ) != 3 )
    {
      std::cout << "failed: InterpolationFilter::filter" << ( isVertical ? "Ver" : "Hor" ) << "_N" << N << "[" << isFirst
                << "][" << isLast << "] bitDepth=" << bd << ": the extremes cases never clipped both below 0 and above the maximum\n";
      passed = false;
    }
  }
  return passed;
}

template<int N, bool isVertical, bool isFirst, bool isLast>
static bool check_filter( InterpolationFilter* ref, InterpolationFilter* opt, unsigned width, unsigned height )
{
  static_assert( N == 2 || N == 4 || N == 6 || N == 8, "Supported taps: 2/4/6/8" );

  std::string str_VerHor = isVertical ? "Ver" : "Hor";

  DimensionGenerator dim;

  // Max buffer size is ( height + 8 ) * srcStride.
  static constexpr unsigned BUF_SIZE = ( MAX_CU_SIZE + 8 ) * ( MAX_CU_SIZE + 8 );
  std::vector<Pel> src( BUF_SIZE );
  std::vector<Pel> dst_ref( BUF_SIZE );
  std::vector<Pel> dst_opt( BUF_SIZE );

  std::ostringstream sstm_test;
  sstm_test << "InterpolationFilter::filter" << str_VerHor << "_N" << N << "[" << isFirst << "][" << isLast << "]"
            << " width=" << width << " height=" << height;
  std::cout << "Testing " << sstm_test.str() << std::endl;

  bool passed = true;

  // One random phase, then fixed ones, as some kernels depend on the taps: the symmetric (half-sample) phases (6-tap: 8
  // of the 4x4 table and 17, the alternative filter; 4-tap: 8, chroma entry 16) and a phase next to them.
  std::vector<int> fracs{ -1 };
  if( N == 8 || N == 4 )
    fracs.insert( fracs.end(), { 8, 7 } );
  else if( N == 6 )
    fracs.insert( fracs.end(), { 8, 17, 9 } );

  // The x86 kernels take their shifts as immediates per bit depth: test both of VVenC's internal bit depths.
  // A first pass reads samples: random ones, then 0 or the maximum. A second pass reads what a first pass outputs.
  for( int fixedFrac : fracs )
  for( unsigned bd : { 8, 10 } )
  for( bool extremes : { false, true } )
  {
    ClpRng clpRng{ ( int )bd };
    unsigned srcStride = dim.get( width, MAX_CU_SIZE + 8 );
    unsigned dstStride = dim.get( width, MAX_CU_SIZE + 8 );

    if( isFirst && !extremes )
      std::generate( src.begin(), src.end(), InputGenerator<Pel>{ bd, /*is_signed=*/false } );
    else if( isFirst )
      std::generate( src.begin(), src.end(), MinMaxGenerator<Pel>{ bd, /*is_signed=*/false } );
    else
      std::generate( src.begin(), src.end(), FirstPassGenerator{ bd, extremes } );

    // The same canary in both outputs, compared over the whole stride, catches writes past the block.
    std::fill( dst_ref.begin(), dst_ref.end(), Pel( 0x5a5a ) );
    std::fill( dst_opt.begin(), dst_opt.end(), Pel( 0x5a5a ) );

    int cStride = isVertical ? srcStride : 1;
    ptrdiff_t src_offset = ( N / 2 - 1 ) * cStride;

    unsigned frac, tapIdx;
    const TFilterCoeff* pCoeff;

    if( N == 8 )
    {
      tapIdx = 0;
      frac = fixedFrac >= 0 ? unsigned( fixedFrac ) : dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS );
      pCoeff = InterpolationFilter::m_lumaFilter[frac];
    }
    else if( N == 6 )
    {
      tapIdx = 3;
      frac = fixedFrac >= 0 ? unsigned( fixedFrac ) : dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS + 1 );
      pCoeff = frac == 17 ? InterpolationFilter::m_lumaAltHpelIFilter : InterpolationFilter::m_lumaFilter4x4[frac];
      src_offset += cStride; // some of the 6-tap filter impementations use 8-tap
    }
    else if( N == 4 )
    {
      tapIdx = 1;
      frac = fixedFrac >= 0 ? unsigned( fixedFrac ) : dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS );
      pCoeff = InterpolationFilter::m_chromaFilter[frac << 1];
    }
    else // N == 2
    {
      tapIdx = 2;
      frac = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
      pCoeff = InterpolationFilter::m_bilinearFilterPrec4[frac];
    }

    if( isVertical )
    {
      ref->m_filterVer[tapIdx][isFirst][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_ref.data(),
                                                 ( int )dstStride, ( int )width, ( int )height, pCoeff );
      opt->m_filterVer[tapIdx][isFirst][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_opt.data(),
                                                 ( int )dstStride, ( int )width, ( int )height, pCoeff );
    }
    else // Horizontal
    {
      ref->m_filterHor[tapIdx][isFirst][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_ref.data(),
                                                 ( int )dstStride, ( int )width, ( int )height, pCoeff );
      opt->m_filterHor[tapIdx][isFirst][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_opt.data(),
                                                 ( int )dstStride, ( int )width, ( int )height, pCoeff );
    }

    std::ostringstream sstm_subtest;
    sstm_subtest << sstm_test.str() << " bitDepth=" << bd << " srcStride=" << srcStride << " dstStride=" << dstStride
                 << " frac=" << frac << " extremes=" << extremes;

    passed = compare_values_2d( sstm_subtest.str(), dst_ref.data(), dst_opt.data(), height, dstStride ) && passed;

    if( isLast && extremes )
    {
      // The output before ClipPel, with the scalar last pass's shift and offset (N != 2)
      const int shift  = IF_FILTER_PREC + ( isFirst ? 0 : std::max<int>( 2, IF_INTERNAL_PREC - ( int )bd ) );
      const int offset = ( 1 << ( shift - 1 ) ) + ( isFirst ? 0 : IF_INTERNAL_OFFS << IF_FILTER_PREC );
      const Pel* firstTap = src.data() + src_offset - ( N / 2 - 1 ) * cStride;
      const TFilterCoeff* taps = pCoeff + ( N == 6 ? 1 : 0 );   // the 6-tap tables keep their taps in entries 1..6
      for( unsigned y = 0; y < height; y++ )
      {
        for( unsigned x = 0; x < width; x++ )
        {
          int sum = 0;
          for( int k = 0; k < N; k++ )
            sum += firstTap[y * srcStride + x + k * cStride] * taps[k];
          const int v = ( sum + offset ) >> shift;
          filterClipHits<N, isVertical, isFirst, isLast>( bd ) |= ( v < 0 ? 1 : 0 ) | ( v > clpRng.max() ? 2 : 0 );
        }
      }
    }
  }

  return passed;
}

template<bool isLast, unsigned width>
static bool check_filterWxH_N8( InterpolationFilter* ref, InterpolationFilter* opt, unsigned height, unsigned num_cases )
{
  static_assert( width == 4 || width == 8 || width == 16, "Width must be either 4, 8, or 16" );

  DimensionGenerator dim;

  // Max buffer size for src is ( height + 7 ) * srcStride.
  std::vector<Pel> src( ( MAX_CU_SIZE + 7 ) * ( MAX_CU_SIZE + 7 ) );
  std::vector<Pel> dst_ref( MAX_CU_SIZE * MAX_CU_SIZE );
  std::vector<Pel> dst_opt( MAX_CU_SIZE * MAX_CU_SIZE );

  bool passed = true;

  // Test 8-bit and 10-bit.
  for( unsigned bd : { 8, 10 } )
  {
    ClpRng clpRng{ ( int )bd };

    InputGenerator<Pel> inp_gen{ bd, /*is_signed=*/false };

    std::ostringstream sstm_test;
    sstm_test << "InterpolationFilter::filter" << width << "x" << height << "[0][" << isLast << "]"
              << " bitDepth=" << bd;
    std::cout << "Testing " << sstm_test.str() << std::endl;

    for( unsigned n = 0; n < num_cases; n++ )
    {
      unsigned srcStride = dim.get( width, MAX_CU_SIZE ) + 7; // srcStride >= width + 7
      unsigned dstStride = dim.get( width, MAX_CU_SIZE );

      const TFilterCoeff *pCoeffH, *pCoeffV;
      if( width == 4 )
      {
        unsigned hCoeff_idx = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
        unsigned vCoeff_idx = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
        pCoeffH = InterpolationFilter::m_lumaFilter4x4[hCoeff_idx];
        pCoeffV = InterpolationFilter::m_lumaFilter4x4[vCoeff_idx];
      }
      else // Include lumaAltHpelIFilter for other widths.
      {
        unsigned hCoeff_idx = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS );
        unsigned vCoeff_idx = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS );
        pCoeffH = hCoeff_idx == LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS
                      ? InterpolationFilter::m_lumaAltHpelIFilter
                      : InterpolationFilter::m_lumaFilter[hCoeff_idx];
        pCoeffV = vCoeff_idx == LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS
                      ? InterpolationFilter::m_lumaAltHpelIFilter
                      : InterpolationFilter::m_lumaFilter[vCoeff_idx];
      }

      // Fill input buffers with unsigned data.
      std::generate( src.begin(), src.end(), inp_gen );

      // The same canary in both outputs, compared over the whole stride, catches writes past the block.
      std::fill( dst_ref.begin(), dst_ref.end(), Pel( 0x5a5a ) );
      std::fill( dst_opt.begin(), dst_opt.end(), Pel( 0x5a5a ) );

      ptrdiff_t src_offset = 3 * ( 1 + srcStride );

      if( width == 4 )
      {
        ref->m_filter4x4[0][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_ref.data(),
                                     ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
        opt->m_filter4x4[0][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_opt.data(),
                                     ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      }
      else if( width == 8 )
      {
        ref->m_filter8xH[0][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_ref.data(),
                                     ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
        opt->m_filter8xH[0][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_opt.data(),
                                     ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      }
      else // width == 16
      {
        ref->m_filter16xH[0][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_ref.data(),
                                       ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
        opt->m_filter16xH[0][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_opt.data(),
                                       ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      }

      std::ostringstream sstm_subtest;
      sstm_subtest << sstm_test.str() << " srcStride=" << srcStride << " dstStride=" << dstStride;

      passed =
          compare_values_2d( sstm_subtest.str(), dst_ref.data(), dst_opt.data(), height, dstStride, dstStride ) && passed;
    }
  }

  return passed;
}

template<bool isLast, unsigned width>
static bool check_filterWxH_N4( InterpolationFilter* ref, InterpolationFilter* opt, unsigned height, unsigned num_cases )
{
  static_assert( width == 4 || width == 8 || width == 16, "Width must be either 4, 8, or 16" );

  DimensionGenerator dim;

  std::vector<Pel> src( MAX_CU_SIZE * MAX_CU_SIZE );
  std::vector<Pel> dst_ref( MAX_CU_SIZE * MAX_CU_SIZE );
  std::vector<Pel> dst_opt( MAX_CU_SIZE * MAX_CU_SIZE );

  bool passed = true;

  // Test 8-bit and 10-bit.
  for( unsigned bd : { 8, 10 } )
  {
    ClpRng clpRng{ ( int )bd };

    InputGenerator<Pel> inp_gen{ bd, /*is_signed=*/false };

    std::ostringstream sstm_test;
    sstm_test << "InterpolationFilter::filter" << width << "x" << height << "[1][" << isLast << "]"
              << " bitDepth=" << bd;
    std::cout << "Testing " << sstm_test.str() << std::endl;

    for( unsigned n = 0; n < num_cases; n++ )
    {
      unsigned srcStride = dim.get( width + 3, MAX_CU_SIZE ); // srcStride >= width + 3
      unsigned dstStride = dim.get( width, MAX_CU_SIZE );

      unsigned hCoeff_idx = dim.get( 0, CHROMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS );
      unsigned vCoeff_idx = dim.get( 0, CHROMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS );
      const TFilterCoeff* pCoeffH = InterpolationFilter::m_chromaFilter[hCoeff_idx];
      const TFilterCoeff* pCoeffV = InterpolationFilter::m_chromaFilter[vCoeff_idx];

      // Fill input buffers with unsigned data.
      std::generate( src.begin(), src.end(), inp_gen );

      // The same canary in both outputs, compared over the whole stride, catches writes past the block.
      std::fill( dst_ref.begin(), dst_ref.end(), Pel( 0x5a5a ) );
      std::fill( dst_opt.begin(), dst_opt.end(), Pel( 0x5a5a ) );

      ptrdiff_t src_offset = 1 + srcStride;

      if( width == 4 )
      {
        ref->m_filter4x4[1][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_ref.data(),
                                     ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
        opt->m_filter4x4[1][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_opt.data(),
                                     ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      }
      else if( width == 8 )
      {
        ref->m_filter8xH[1][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_ref.data(),
                                     ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
        opt->m_filter8xH[1][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_opt.data(),
                                     ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      }
      else // width == 16
      {
        ref->m_filter16xH[1][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_ref.data(),
                                       ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
        opt->m_filter16xH[1][isLast]( clpRng, src.data() + src_offset, ( int )srcStride, dst_opt.data(),
                                       ( int )dstStride, ( int )width, ( int )height, pCoeffH, pCoeffV );
      }

      std::ostringstream sstm_subtest;
      sstm_subtest << sstm_test.str() << " srcStride=" << srcStride << " dstStride=" << dstStride;

      passed =
          compare_values_2d( sstm_subtest.str(), dst_ref.data(), dst_opt.data(), height, dstStride, dstStride ) && passed;
    }
  }

  return passed;
}

template<unsigned isFirst, unsigned isLast>
static bool check_filterCopy( InterpolationFilter* ref, InterpolationFilter* opt, unsigned num_cases, bool biMCForDMVR )
{
  DimensionGenerator dim;

  static constexpr size_t buf_size = MAX_CU_SIZE * MAX_CU_SIZE;

  std::vector<Pel> src( buf_size );
  std::vector<Pel> dst_ref( buf_size );
  std::vector<Pel> dst_opt( buf_size );

  bool passed = true;

  // Test 8-bit and 10-bit.
  for( unsigned bd : { 8, 10 } )
  {
    ClpRng clpRng{ ( int )bd };
    InputGenerator<Pel> inp_gen{ bd, /*is_signed=*/false };

    std::ostringstream sstm_test;
    sstm_test << "InterpolationFilter::filterCopy[" << isFirst << "][" << isLast << "]"
              << " biMCForDMVR=" << std::boolalpha << biMCForDMVR << " bitDepth=" << bd;
    std::cout << "Testing " << sstm_test.str() << std::endl;

    for( unsigned n = 0; n < num_cases; n++ )
    {
      unsigned height    = dim.get( 1, MAX_CU_SIZE );
      // DMVR's bilinear search copies blocks of its width + 4: test 20, 36 and 68 first
      static const unsigned dmvrWidths[3] = { 20, 36, 68 };
      unsigned width     = biMCForDMVR && n < 3 ? dmvrWidths[n] : dim.get( 1, MAX_CU_SIZE );
      unsigned srcStride = dim.get( width, MAX_CU_SIZE );
      unsigned dstStride = dim.get( width, MAX_CU_SIZE );

      // filterCopy[0][1] reads what a first filter pass outputs, with overshoot in every other case. The other copies
      // read samples ([0][0] is not used by the encoder).
      if( isFirst || !isLast )
        std::generate( src.begin(), src.end(), inp_gen );
      else
        std::generate( src.begin(), src.end(), FirstPassGenerator{ bd, ( n & 1 ) != 0 } );

      // The same canary in both outputs, compared over the whole stride, catches writes past the block.
      std::fill( dst_ref.begin(), dst_ref.end(), Pel( 0x5a5a ) );
      std::fill( dst_opt.begin(), dst_opt.end(), Pel( 0x5a5a ) );

      ref->m_filterCopy[isFirst][isLast]( clpRng, src.data(), ( int )srcStride, dst_ref.data(), ( int )dstStride,
                                          ( int )width, ( int )height, biMCForDMVR );
      opt->m_filterCopy[isFirst][isLast]( clpRng, src.data(), ( int )srcStride, dst_opt.data(), ( int )dstStride,
                                          ( int )width, ( int )height, biMCForDMVR );

      std::ostringstream sstm_subtest;
      sstm_subtest << sstm_test.str() << " srcStride=" << srcStride << " dstStride=" << dstStride << " w=" << width
                   << " h=" << height;

      passed =
          compare_values_2d( sstm_subtest.str(), dst_ref.data(), dst_opt.data(), height, dstStride, dstStride ) && passed;
    }
  }

  return passed;
}

template<typename G>
static bool check_one_xWeightedGeoBlk( InterpolationFilter* ref, InterpolationFilter* opt, int src0Stride,
                                       int src1Stride, int dstStride, int width, int height, int bitDepth,
                                       G input_generator )
{
  CHECK( src0Stride < width, "Src0tride must be greater than or equal to width" );
  CHECK( src1Stride < width, "Src1tride must be greater than or equal to width" );
  CHECK( dstStride < width, "DstStride must be greater than or equal to width" );

  std::ostringstream sstm;
  sstm << "xWeightedGeoBlk src0Stride=" << src0Stride << "src1Stride=" << src1Stride << " dstStride=" << dstStride
       << " w=" << width << " h=" << height;

  std::vector<Pel> src0( src0Stride * height );
  std::vector<Pel> src1( src1Stride * height );
  std::vector<Pel> dst_ref( dstStride * height );
  std::vector<Pel> dst_opt( dstStride * height );

  // Initialize source buffers.
  std::generate( src0.begin(), src0.end(), input_generator );
  std::generate( src1.begin(), src1.end(), input_generator );

  DimensionGenerator rng;

  auto allChromaLuma = { VVENC_CHROMA_400, VVENC_CHROMA_420, VVENC_CHROMA_422, VVENC_CHROMA_444 };
  auto halfResolutionChroma = { VVENC_CHROMA_420, VVENC_CHROMA_422 };
  auto fullResolutionChromaLuma = { VVENC_CHROMA_400, VVENC_CHROMA_444 };

  // Smallest luma block used is 8 pixels and if width is 4, it will occur to chroma only.
  ChromaFormat chromaFormat =
      width == 4 ? rng.getOneOf<ChromaFormat>( halfResolutionChroma ) : rng.getOneOf<ChromaFormat>( allChromaLuma );
  // 422 or 444, height must be >= 8 (else out of bound access at geo offset table).
  chromaFormat = height == 4 ? VVENC_CHROMA_420 : chromaFormat;
  // Limit luma width/height in range 64 (else out of bound access at geo offset table).
  chromaFormat = width == 64 || height == 64 ? rng.getOneOf<ChromaFormat>( fullResolutionChromaLuma ) : chromaFormat;

  auto compLuma = { COMP_Y };
  auto compChroma = { COMP_Cb, COMP_Cr };
  // Only luma plane exists for 400.
  ComponentID compIdx = chromaFormat == VVENC_CHROMA_400 ? rng.getOneOf<ComponentID>( compLuma )
                                                         : rng.getOneOf<ComponentID>( compChroma );

  // VVENC_CHROMA_420 : Chroma at half resolution in both directions.
  // VVENC_CHROMA_422 : Chroma at half horizontal resolution, full vertical resolution.
  SizeType luma_width = chromaFormat == VVENC_CHROMA_420 || chromaFormat == VVENC_CHROMA_422 ? width * 2 : width;
  SizeType luma_height = chromaFormat == VVENC_CHROMA_420 ? height * 2 : height;

  CHECK( luma_width > 64, "luma_width out of bounds for geo weight offset tables" );
  CHECK( luma_height > 64, "luma_height out of bounds for geo weight offset tables" );
  CHECK( luma_width < 8, "luma_width out of bounds for geo weight offset tables" );
  CHECK( luma_height < 8, "luma_height out of bounds for geo weight offset tables" );

  const UnitArea localUnitArea{ chromaFormat, Area( 0, 0, luma_width, luma_height ) };
  const CodingUnit cu{ localUnitArea };

  const uint8_t splitDir = rng.get( 0, GEO_NUM_PARTITION_MODE - 1 );

  ClpRngs clpRng;
  clpRng.bd = bitDepth;

  Size sz{ luma_width, luma_height }; // Unused in weightedGeoBlk.
  AreaBuf<Pel> areaBufDst_ref{ dst_ref.data(), dstStride, sz };
  AreaBuf<Pel> areaBufDst_opt{ dst_opt.data(), dstStride, sz };
  AreaBuf<Pel> areaBufSrc0{ src0.data(), src0Stride, sz };
  AreaBuf<Pel> areaBufSrc1{ src1.data(), src1Stride, sz };

  // Give all three planes same buffer, as only one of them is active in weightedGeoBlk.
  PelUnitBuf dstUnitBuf_opt{
      chromaFormat,
      areaBufDst_opt, // COMP_Y
      areaBufDst_opt, // COMP_Cb
      areaBufDst_opt  // COMP_Cr
  };
  PelUnitBuf dstUnitBuf_ref{ chromaFormat, areaBufDst_ref, areaBufDst_ref, areaBufDst_ref };
  PelUnitBuf src0UnitBuf{ chromaFormat, areaBufSrc0, areaBufSrc0, areaBufSrc0 };
  PelUnitBuf src1UnitBuf{ chromaFormat, areaBufSrc1, areaBufSrc1, areaBufSrc1 };

  ref->m_weightedGeoBlk( clpRng, cu, width, height, compIdx, splitDir, dstUnitBuf_ref, src0UnitBuf, src1UnitBuf );
  opt->m_weightedGeoBlk( clpRng, cu, width, height, compIdx, splitDir, dstUnitBuf_opt, src0UnitBuf, src1UnitBuf );
  return compare_values_2d( sstm.str(), dst_ref.data(), dst_opt.data(), height, width, dstStride );
}

static bool check_xWeightedGeoBlk( InterpolationFilter* ref, InterpolationFilter* opt, unsigned num_cases, int width,
                                   int height )
{
  printf( "Testing InterpolationFilter::xWeightedGeoBlk w=%d h=%d\n", width, height );
  InputGenerator<TCoeff> g{ 14 };
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    for( int bitDepth : { 8, 10 } )
    {
      unsigned src0Stride = rng.get( width, MAX_CU_SIZE );
      unsigned src1Stride = rng.get( width, MAX_CU_SIZE );
      unsigned dstStride  = rng.get( width, MAX_CU_SIZE );
      if( !check_one_xWeightedGeoBlk( ref, opt, src0Stride, src1Stride, dstStride, width, height, bitDepth, g ) )
      {
        return false;
      }
    }
  }

  return true;
}

static bool check_filterN2_2D( InterpolationFilter* ref, InterpolationFilter* opt, unsigned width, unsigned height,
                               unsigned num_cases )
{
  DimensionGenerator dim;
  const int w = width + 4;  // Input width is the CU width + 4.
  const int h = height + 4; // Input height is the CU height + 4.

  const int bufferSize = ( MAX_CU_SIZE + 5 ) * ( MAX_CU_SIZE + 5 );
  std::vector<Pel> src( bufferSize );
  std::vector<Pel> dst_ref( bufferSize );
  std::vector<Pel> dst_opt( bufferSize );

  bool passed = true;

  std::ostringstream sstm_test;
  sstm_test << "InterpolationFilter::filterN2_2D " << width << "x" << height;
  std::cout << "Testing " << sstm_test.str() << std::endl;

  // the first pass's shift depends on the bit depth: test 8 and 10 bit
  for( unsigned bd : { 8, 10 } )
  for( unsigned n = 0; n < num_cases; n++ )
  {
    ClpRng clpRng{ ( int )bd };
    InputGenerator<Pel> inp_gen{ bd, /*is_signed=*/false };
    unsigned srcStride = dim.get( w, MAX_CU_SIZE + 4 );
    unsigned dstStride = dim.get( w, MAX_CU_SIZE + 4 );

    unsigned fracX = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
    unsigned fracY = dim.get( 0, LUMA_INTERPOLATION_FILTER_SUB_SAMPLE_POSITIONS - 1 );
    const TFilterCoeff* ch = InterpolationFilter::m_bilinearFilterPrec4[fracX];
    const TFilterCoeff* cv = InterpolationFilter::m_bilinearFilterPrec4[fracY];

    std::generate( src.begin(), src.end(), inp_gen );
    // the same canary in both outputs, compared over the whole stride, catches writes past the block
    std::fill( dst_ref.begin(), dst_ref.end(), Pel( 0x5a5a ) );
    std::fill( dst_opt.begin(), dst_opt.end(), Pel( 0x5a5a ) );

    ref->m_filterN2_2D( clpRng, src.data(), ( int )srcStride, dst_ref.data(), ( int )dstStride, w, h, ch, cv );
    opt->m_filterN2_2D( clpRng, src.data(), ( int )srcStride, dst_opt.data(), ( int )dstStride, w, h, ch, cv );

    std::ostringstream sstm_subtest;
    sstm_subtest << sstm_test.str() << " bitDepth=" << bd << " width=" << w << " height=" << h << " srcStride=" << srcStride
                 << " dstStride=" << dstStride << " fracX=" << fracX << " fracY=" << fracY;

    passed = compare_values_2d( sstm_subtest.str(), dst_ref.data(), dst_opt.data(), h, dstStride ) && passed;
  }

  return passed;
}

// filterAffineLumaBlock must equal the 4x4 subblock calls of xPredAffineBlk (filter4x4, filterHor and filterVer) that
// it replaces: fraction pairs incl. 0, isLast both, 8 and 10 bits, random and extreme samples.
static bool check_filterAffineLumaBlock( InterpolationFilter* filter, const char* name )
{
  const int pad       = 8;   // the 6-tap filters read 2 samples before the block and 3 after it
  const int srcStride = MAX_CU_SIZE + 2 * pad;
  std::vector<Pel> src( srcStride * ( MAX_CU_SIZE + 2 * pad ) );
  std::vector<Pel> block( MAX_CU_SIZE * MAX_CU_SIZE ), subblocks( MAX_CU_SIZE * MAX_CU_SIZE );
  std::vector<Pel> tmp( MAX_CU_SIZE * ( MAX_CU_SIZE + 5 ) );
  const Pel* org = src.data() + pad * srcStride + pad;

  std::cout << "Testing InterpolationFilter::filterAffineLumaBlock (" << name << ")" << std::endl;
  bool passed = true;
  for( int bd : { 8, 10 } )
  {
    const ClpRng clpRng{ bd };
    for( bool extreme : { false, true } )
    {
      if( extreme )
      {
        std::generate( src.begin(), src.end(), MinMaxGenerator<Pel>( bd, /*is_signed=*/false ) );
      }
      else
      {
        std::generate( src.begin(), src.end(), InputGenerator<Pel>( bd, /*is_signed=*/false ) );
      }
      for( const Size& size : { Size( 8, 8 ), Size( 16, 8 ), Size( 8, 16 ), Size( 32, 32 ), Size( 128, 128 ) } )
      {
        const int width  = size.width;
        const int height = size.height;
        // Every fraction pair (x in the low 4 bits) at the small sizes, which already run every kernel the larger
        // sizes use (their column loops do not depend on the fraction); at the larger sizes, which add the extent,
        // strides and the tmp offset, a few pairs of each kind: both 0, x only, y only, both.
        std::vector<int> fracPairs = { 0x00, 0x07, 0x70, 0x5B, 0xF1, 0x8F, 0x18, 0xFF };
        if( width * height <= 128 )
        {
          fracPairs.resize( 256 );
          std::iota( fracPairs.begin(), fracPairs.end(), 0 );
        }
        for( int fracPair : fracPairs )
        {
          const int fracX = fracPair & 15;
          const int fracY = fracPair >> 4;
          for( bool isLast : { false, true } )
          {
            filter->filterAffineLumaBlock( org, srcStride, block.data(), width, tmp.data(), width, height, fracX, fracY,
                                           isLast, CHROMA_420, clpRng );
            for( int y = 0; y < height; y += 4 )
            {
              for( int x = 0; x < width; x += 4 )
              {
                const Pel* s = org + y * srcStride + x;
                Pel*       d = subblocks.data() + y * width + x;
                if( fracX && fracY )
                {
                  filter->filter4x4( COMP_Y, s, srcStride, d, width, 4, 4, fracX, fracY, isLast, CHROMA_420, clpRng );
                }
                else if( !fracY )
                {
                  filter->filterHor( COMP_Y, s, srcStride, d, width, 4, 4, fracX, isLast, CHROMA_420, clpRng );
                }
                else
                {
                  filter->filterVer( COMP_Y, s, srcStride, d, width, 4, 4, fracY, true, isLast, CHROMA_420, clpRng );
                }
              }
            }
            if( !std::equal( block.begin(), block.begin() + width * height, subblocks.begin() ) )
            {
              printf( "filterAffineLumaBlock %dx%d frac %d %d isLast %d bd %d extreme %d: differs from the 4x4 calls\n",
                      width, height, fracX, fracY, isLast, bd, extreme );
              passed = false;
            }
          }
        }
      }
    }
  }
  return passed;
}

static bool test_InterpolationFilter()
{
  InterpolationFilter ref;
  InterpolationFilter opt;

  ref.initInterpolationFilter( /*enable=*/false );
  opt.initInterpolationFilter( /*enable=*/true );

  unsigned num_cases = NUM_CASES;
  bool passed = check_filterAffineLumaBlock( &ref, "C" );
  passed      = check_filterAffineLumaBlock( &opt, "SIMD" ) && passed;

  for( int height : { 4, 8, 16, 32, 64 } )
  {
    for( int width : { 4, 8, 16, 32, 64 } )
    {
      // Skip invalid 4×64 and 64×4 cases.
      if( ( width == 4 && height == 64 ) || ( width == 64 && height == 4 ) )
      {
        continue;
      }
      passed = check_xWeightedGeoBlk( &ref, &opt, num_cases, width, height ) && passed;
    }
  }

  for( unsigned height : { 1, 4, 8, 16, 32, 64, 128 } )
  {
    for( unsigned width : { 1, 4, 8, 16, 32, 64, 128 } )
    {
      // Luma 6-tap
      passed = check_filter<6, 0, 1, 0>( &ref, &opt, width, height + 5 ) && passed; // height + N - 1
      passed = check_filter<6, 0, 1, 1>( &ref, &opt, width, height ) && passed;
      passed = check_filter<6, 1, 0, 0>( &ref, &opt, width, height ) && passed;
      passed = check_filter<6, 1, 0, 1>( &ref, &opt, width, height ) && passed;
      passed = check_filter<6, 1, 1, 0>( &ref, &opt, width, height ) && passed;
      passed = check_filter<6, 1, 1, 1>( &ref, &opt, width, height ) && passed;
      // Luma 8-tap
      passed = check_filter<8, 0, 1, 0>( &ref, &opt, width, height + 7 ) && passed; // height + N - 1
      passed = check_filter<8, 0, 1, 1>( &ref, &opt, width, height ) && passed;
      passed = check_filter<8, 1, 0, 0>( &ref, &opt, width, height ) && passed;
      passed = check_filter<8, 1, 0, 1>( &ref, &opt, width, height ) && passed;
      passed = check_filter<8, 1, 1, 0>( &ref, &opt, width, height ) && passed;
      passed = check_filter<8, 1, 1, 1>( &ref, &opt, width, height ) && passed;
    }
  }
  for( unsigned height : { 1, 2, 4, 8, 16, 32, 64, 128 } )
  {
    for( unsigned width : { 1, 2, 4, 8, 12, 16, 20, 24, 32, 64, 128 } )
    {
      // Chroma 4-tap
      passed = check_filter<4, 0, 1, 0>( &ref, &opt, width, height + 3 ) && passed; // height + N - 1
      passed = check_filter<4, 0, 1, 1>( &ref, &opt, width, height ) && passed;
      passed = check_filter<4, 1, 0, 0>( &ref, &opt, width, height ) && passed;
      passed = check_filter<4, 1, 0, 1>( &ref, &opt, width, height ) && passed;
      passed = check_filter<4, 1, 1, 0>( &ref, &opt, width, height ) && passed;
      passed = check_filter<4, 1, 1, 1>( &ref, &opt, width, height ) && passed;
    }
  }
  for( unsigned height : { 8, 16, 32, 64, 128 } )
  {
    for( unsigned width : { 8, 16, 32, 64, 128 } )
    {
      // Bilinear 2-tap: height and width are padded by four.
      passed = check_filter<2, 0, 1, 0>( &ref, &opt, width + 4, height + 4 ) && passed;
      passed = check_filter<2, 1, 1, 0>( &ref, &opt, width + 4, height + 4 ) && passed;
    }
  }

  // every last pass clipped below 0 and above the maximum at both bit depths in some extremes case
  passed = check_filterClipCoverage<6, 0, 1, 1>() && check_filterClipCoverage<6, 1, 0, 1>() && check_filterClipCoverage<6, 1, 1, 1>() && passed;
  passed = check_filterClipCoverage<8, 0, 1, 1>() && check_filterClipCoverage<8, 1, 0, 1>() && check_filterClipCoverage<8, 1, 1, 1>() && passed;
  passed = check_filterClipCoverage<4, 0, 1, 1>() && check_filterClipCoverage<4, 1, 0, 1>() && check_filterClipCoverage<4, 1, 1, 1>() && passed;

  // The width = 4 case is only called with height = 4.
  passed = check_filterWxH_N8<false, 4>( &ref, &opt, 4, num_cases ) && passed;
  passed = check_filterWxH_N8<true, 4>( &ref, &opt, 4, num_cases ) && passed;
  for( unsigned height : { 4, 8, 16, 32, 64, 128 } )
  {
    passed = check_filterWxH_N8<false, 8>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N8<true, 8>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N8<false, 16>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N8<true, 16>( &ref, &opt, height, num_cases ) && passed;
  }

  // The width = 4 case is only called with height = 4.
  passed = check_filterWxH_N4<false, 4>( &ref, &opt, 4, num_cases ) && passed;
  passed = check_filterWxH_N4<true, 4>( &ref, &opt, 4, num_cases ) && passed;
  for( unsigned height : { 2, 4, 8, 16, 32 } )
  {
    passed = check_filterWxH_N4<false, 8>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N4<true, 8>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N4<false, 16>( &ref, &opt, height, num_cases ) && passed;
    passed = check_filterWxH_N4<true, 16>( &ref, &opt, height, num_cases ) && passed;
  }

  passed = check_filterCopy<0, 0>( &ref, &opt, num_cases, false ) && passed;
  passed = check_filterCopy<0, 1>( &ref, &opt, num_cases, false ) && passed;
  passed = check_filterCopy<1, 0>( &ref, &opt, num_cases, false ) && passed;
  passed = check_filterCopy<1, 1>( &ref, &opt, num_cases, false ) && passed;
  passed = check_filterCopy<1, 0>( &ref, &opt, num_cases, true ) && passed;

  // filterN2_2D
  for( unsigned height : { 8, 16, 32, 64, 128 } )
  {
    for( unsigned width : { 8, 16, 32, 64, 128 } )
    {
      passed = check_filterN2_2D( &ref, &opt, width, height, num_cases ) && passed;
    }
  }

  return passed;
}
#endif // ENABLE_SIMD_OPT_MCIF

#if ENABLE_SIMD_OPT_ALF
#define MAX_NUM_ALF_TRANSPOSE_ID 4

template<typename G>
static bool check_one_deriveClassificationBlk( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, int w, int h,
                                               int bitDepth, int vbCTUHeight, int vbPos, int dstY, G input_generator )
{
  std::ostringstream sstm;
  sstm << "deriveClassificationBlk w=" << w << " h=" << h << " bitDepth=" << bitDepth << " vbCTUHeight=" << vbCTUHeight
       << " vbPos=" << vbPos << " dstY=" << dstY;

  // The classification reads 3 samples around the block, its SIMD kernels whole vectors.
  constexpr int margin    = 16;
  const int     picWidth  = w + 2 * margin;
  const int     picHeight = h + 2 * margin;
  std::vector<Pel> picture( picWidth * picHeight );
  std::generate( picture.begin(), picture.end(), input_generator );
  const CPelBuf srcLuma( picture.data(), picWidth, Size( picWidth, picHeight ) );

  // Every 4x4 unit of the largest block, so that writes outside the block show too.
  constexpr int              numUnits = ( MAX_CU_SIZE / 4 ) * ( MAX_CU_SIZE / 4 );
  std::vector<AlfClassifier> classRef( numUnits, AlfClassifier( 0, 0 ) );
  std::vector<AlfClassifier> classOpt( numUnits, AlfClassifier( 0, 0 ) );

  const Area blkDst( 0, dstY, w, h );
  const Area blk( margin, margin, w, h );
  ref->m_deriveClassificationBlk( classRef.data(), srcLuma, blkDst, blk, bitDepth + 4, vbCTUHeight, vbPos );
  opt->m_deriveClassificationBlk( classOpt.data(), srcLuma, blkDst, blk, bitDepth + 4, vbCTUHeight, vbPos );

  for( int i = 0; i < numUnits; i++ )
  {
    if( classRef[i].classIdx != classOpt[i].classIdx || classRef[i].transposeIdx != classOpt[i].transposeIdx )
    {
      std::cout << "failed: " << sstm.str() << "\n  mismatch at unit " << i << ": ref=" << +classRef[i].classIdx << "/"
                << +classRef[i].transposeIdx << " opt=" << +classOpt[i].classIdx << "/" << +classOpt[i].transposeIdx
                << "\n";
      return false;
    }
  }
  return true;
}

static bool check_deriveClassificationBlk( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt )
{
  printf( "Testing AdaptiveLoopFilter::deriveClassificationBlk\n" );

  struct VirtualBoundaryCase
  {
    int ctuHeight;
    int vbPos;
    int dstY;
  };
  std::vector<VirtualBoundaryCase> vbCases;
  for( int ctuHeight : { 64, 128 } )
  {
    // ALF's luma virtual boundary lies 4 rows above the CTU's bottom; blocks starting at the picture top, below it
    // and at the rows the classification treats differently next to the boundary.
    const int vbPos = ctuHeight - 4;
    for( int dstY : { 0, 8, vbPos - 8, vbPos - 4, vbPos } )
    {
      vbCases.push_back( { ctuHeight, vbPos, dstY } );
    }
  }
  vbCases.push_back( { 128, 2 * 128, 64 } );   // a virtual boundary no row meets

  DimensionGenerator rng;
  for( int bitDepth : { 8, 10, 12 } )
  {
    InputGenerator<Pel>  randomSamples{ static_cast<unsigned>( bitDepth ), /*is_signed=*/false };
    MinMaxGenerator<Pel> extremeSamples{ static_cast<unsigned>( bitDepth ), /*is_signed=*/false };
    for( const VirtualBoundaryCase& vb : vbCases )
    {
      // the largest block and three random ones, all multiples of 8 as the encoder's
      for( int size = 0; size < 4; size++ )
      {
        const int w = size == 0 ? 128 : rng.get( 8, 128, 8 );
        const int h = size == 0 ? 128 : rng.get( 8, 128, 8 );
        if( !check_one_deriveClassificationBlk( ref, opt, w, h, bitDepth, vb.ctuHeight, vb.vbPos, vb.dstY,
                                                randomSamples ) ||
            !check_one_deriveClassificationBlk( ref, opt, w, h, bitDepth, vb.ctuHeight, vb.vbPos, vb.dstY,
                                                extremeSamples ) )
        {
          return false;
        }
      }
    }
  }
  return true;
}

template<typename G>
static bool check_one_filterBlkCcAlf( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, CodingStructure& cs,
                                      ComponentID compId, int w, int h, int bitDepth, int vbCTUHeight, int dstX,
                                      int dstY, int dstStride, const int16_t* coeff, G input_generator )
{
  const ChromaFormat chromaFormat = cs.slice->sps->chromaFormatIdc;
  const int          vbPos        = vbCTUHeight - ALF_VB_POS_ABOVE_CTUROW_LUMA;
  const int          scaleX       = getComponentScaleX( compId, chromaFormat );
  const int          scaleY       = getComponentScaleY( compId, chromaFormat );

  std::ostringstream sstm;
  sstm << "filterBlkCcAlf chromaFormat=" << int( chromaFormat ) << " compId=" << int( compId ) << " w=" << w
       << " h=" << h << " bitDepth=" << bitDepth << " vbCTUHeight=" << vbCTUHeight << " dstX=" << dstX
       << " dstY=" << dstY << " dstStride=" << dstStride << " coeff=";
  for( int i = 0; i < MAX_NUM_CC_ALF_CHROMA_COEFF; i++ )
  {
    sstm << ( i ? "," : "" ) << coeff[i];
  }

  // The luma of the block, with a margin for the taps one row above, two rows below and one column to each side, and
  // for whole vector loads.
  constexpr int    margin  = 16;
  const int        lumaW   = ( w << scaleX ) + 2 * margin;
  const int        lumaH   = ( h << scaleY ) + 2 * margin;
  std::vector<Pel> luma( lumaW * lumaH );
  std::generate( luma.begin(), luma.end(), input_generator );
  const AreaBuf<const Pel> lumaBuf( luma.data(), lumaW, Size( lumaW, lumaH ) );
  const CPelUnitBuf        recSrc( chromaFormat, lumaBuf, lumaBuf, lumaBuf );
  const Area               blkSrc( margin, margin, w << scaleX, h << scaleY );

  // The filter adds to the chroma samples in place. The buffer ends after the block: a store past it is caught by the
  // sanitizers, one into the stride or next to the block by the compare of the whole buffer.
  const Area       blkDst( dstX, dstY, w, h );
  std::vector<Pel> chromaRef( ( dstY + h - 1 ) * dstStride + dstX + w );
  std::generate( chromaRef.begin(), chromaRef.end(), input_generator );
  std::vector<Pel> chromaOpt = chromaRef;
  const PelBuf     dstRef( chromaRef.data(), dstStride, Size( dstX + w, dstY + h ) );
  const PelBuf     dstOpt( chromaOpt.data(), dstStride, Size( dstX + w, dstY + h ) );

  ClpRngs clpRngs;
  clpRngs.bd = bitDepth;

  ref->m_filterCcAlf( dstRef, recSrc, blkDst, blkSrc, compId, coeff, clpRngs, cs, vbCTUHeight, vbPos );
  opt->m_filterCcAlf( dstOpt, recSrc, blkDst, blkSrc, compId, coeff, clpRngs, cs, vbCTUHeight, vbPos );

  return compare_values_1d( sstm.str(), chromaRef.data(), chromaOpt.data(), unsigned( chromaRef.size() ) );
}

static bool check_filterBlkCcAlf( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt )
{
  printf( "Testing AdaptiveLoopFilter::filterBlkCcAlf\n" );

  // SPS holds arrays sized by MAX_NUM_SUB_PICS, too large for the stack.
  auto            sps = std::make_unique<SPS>();
  Slice           slice;
  XUCache         xuCache;
  std::mutex      csMutex;
  CodingStructure cs{ xuCache, &csMutex };
  slice.sps = sps.get();
  cs.slice  = &slice;

  // The coefficients of the bitstream: 0 and +-2^k up to 64; the eighth is padding, 0 as in the encoder's arrays.
  static const std::vector<int16_t> coeffValues{ 0, 1, 2, 4, 8, 16, 32, 64, -1, -2, -4, -8, -16, -32, -64 };

  // 4:2:2 is left out: the x86 kernels filter it with the 4:2:0 path, which does not skip the two luma rows at the
  // virtual boundary that the C code skips when chroma has full height, so they differ from C there.
  DimensionGenerator rng;
  for( ChromaFormat chromaFormat : { CHROMA_420, CHROMA_444 } )
  {
    sps->chromaFormatIdc = chromaFormat;
    for( int bitDepth : { 8, 10 } )
    {
      InputGenerator<Pel>  randomSamples{ static_cast<unsigned>( bitDepth ), /*is_signed=*/false };
      MinMaxGenerator<Pel> extremeSamples{ static_cast<unsigned>( bitDepth ), /*is_signed=*/false };
      for( int vbCTUHeight : { 32, 64, 128 } )
      {
        for( int w : { 4, 8, 12, 16, 32, 64 } )
        {
          for( int h : { 4, 8, 16, 32, 64 } )
          {
            const ComponentID compId = rng.getOneOf<ComponentID>( { COMP_Cb, COMP_Cr } );
            const int         scaleY = getComponentScaleY( compId, chromaFormat );
            // a block starting at the 4-row group of the virtual boundary or the one above it, or anywhere in the first
            // two CTUs
            const int vbGroup = ( ( vbCTUHeight - ALF_VB_POS_ABOVE_CTUROW_LUMA ) >> scaleY ) & ~3;
            const int anyRow  = rng.get( 0, ( 2 * vbCTUHeight ) >> scaleY, 4 );
            const int dstY    = rng.getOneOf<int>( { vbGroup - 4, vbGroup, anyRow } );
            const int dstX      = rng.get( 0, 64, 4 );
            const int dstStride = dstX + w + rng.getOneOf<int>( { 0, int( rng.get( 1, 64 ) ) } );

            int16_t randomCoeff[MAX_NUM_CC_ALF_CHROMA_COEFF] = { 0 };
            int16_t extremeCoeff[MAX_NUM_CC_ALF_CHROMA_COEFF] = { 0 };
            for( int i = 0; i < MAX_NUM_CC_ALF_CHROMA_COEFF - 1; i++ )
            {
              randomCoeff[i]  = rng.getOneOf<int16_t>( coeffValues );
              extremeCoeff[i] = rng.getOneOf<int16_t>( { -64, 64 } );
            }

            if( !check_one_filterBlkCcAlf( ref, opt, cs, compId, w, h, bitDepth, vbCTUHeight, dstX, dstY, dstStride,
                                           randomCoeff, randomSamples ) ||
                !check_one_filterBlkCcAlf( ref, opt, cs, compId, w, h, bitDepth, vbCTUHeight, dstX, dstY, dstStride,
                                           extremeCoeff, extremeSamples ) )
            {
              return false;
            }
          }
        }
      }
    }
  }
  return true;
}

template<typename G>
static bool check_one_filterBlk( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, int srcStride, int dstStride,
                                 unsigned int w, unsigned int h, G input_generator, unsigned int linearIndex )
{
  CHECK( srcStride < w, "SrcStride must be greater than or equal to width." );
  CHECK( dstStride < w, "DstStride must be greater than or equal to width." );

  std::ostringstream sstm;
  sstm << "filterBlk linearIndex=" << linearIndex << " srcStride=" << srcStride << " dstStride=" << dstStride
       << " w=" << w << " h=" << h;

  ClpRng clpRng{ 10 };

  DimensionGenerator rng;

  int dstX = rng.get( 0, MAX_CU_SIZE, 8 );
  int dstY = rng.get( 0, MAX_CU_SIZE, 8 );

  const Area blk{ 0, 0, w, h };
  const Area blkDst{ dstX, dstY, w, h };
  sstm << " dstX=" << dstX << " dstY=" << dstY;

  // Padding to src memory so that filterBlk can safely index [-3,+3] rows. dst ends after the block: a store past it is
  // caught by the sanitizers, one into the stride by the compare of the whole buffer.
  constexpr int pad = 3;
  std::vector<Pel> src( ( blk.y + h + 2 * pad ) * srcStride + blk.x + 2 * pad );
  std::vector<Pel> dst_ref( ( blkDst.y + h - 1 ) * dstStride + blkDst.x + w );
  std::vector<Pel> dst_opt( ( blkDst.y + h - 1 ) * dstStride + blkDst.x + w );
  std::generate( src.begin(), src.end(), input_generator );

  Size sz{ w, h };
  AreaBuf<const Pel> areaBufSrc{ src.data() + pad * srcStride + pad, srcStride, sz };
  AreaBuf<Pel> areaBufDst_ref{ dst_ref.data(), dstStride, sz };
  AreaBuf<Pel> areaBufDst_opt{ dst_opt.data(), dstStride, sz };

  XUCache xuCache;
  std::mutex csMutex;
  CodingStructure cs{ xuCache, &csMutex }; // Dummy CodingStructure for filterBlk (unused).

  ComponentID compId = COMP_Y;
  ChromaFormat chromaFormat = CHROMA_400;

  // Give all three planes same buffer, as only one of them is active in filterBlk.
  PelUnitBuf dstUnitBuf_ref{
      chromaFormat,
      areaBufDst_ref, // COMP_Y
      areaBufDst_ref, // COMP_Cb
      areaBufDst_ref  // COMP_Cr
  };
  PelUnitBuf dstUnitBuf_opt{ chromaFormat, areaBufDst_opt, areaBufDst_opt, areaBufDst_opt };
  CPelUnitBuf srcUnitBuf{ chromaFormat, areaBufSrc, areaBufSrc, areaBufSrc };

  const int numClassBlocksInCTU = ( MAX_CU_SIZE * MAX_CU_SIZE ) >> 4;
  std::vector<AlfClassifier> classifier;
  for( unsigned i = 0; i < numClassBlocksInCTU; ++i )
  {
    const uint8_t classIdx = rng.get( 0, MAX_NUM_ALF_CLASSES - 1 );
    const uint8_t transposeIdx = rng.get( 0, MAX_NUM_ALF_TRANSPOSE_ID - 1 );
    classifier.emplace_back( classIdx, transposeIdx );
  }

  const int vbCTUHeight = rng.getOneOf<int>( { 32, 64, 128 } );
  const int vbPos = vbCTUHeight - ALF_VB_POS_ABOVE_CTUROW_LUMA;

  // Build coefficient and clip arrays for all classes and transpose variants.
  constexpr size_t LumaSz = MAX_NUM_ALF_TRANSPOSE_ID * MAX_NUM_ALF_CLASSES * MAX_NUM_ALF_LUMA_COEFF;
  std::vector<short> coeffLuma( LumaSz );
  std::vector<short> clipLuma( LumaSz );

  for( unsigned t = 0; t < MAX_NUM_ALF_TRANSPOSE_ID; ++t )
  {
    for( unsigned c = 0; c < MAX_NUM_ALF_CLASSES; ++c )
    {
      int offset = ( t * MAX_NUM_ALF_CLASSES + c ) * MAX_NUM_ALF_LUMA_COEFF;
      auto coeff_idx = rng.get( 0, ALF_FIXED_FILTER_NUM - 1 );
      for( unsigned i = 0; i < MAX_NUM_ALF_LUMA_COEFF; ++i )
      {
        coeffLuma[offset + i] = static_cast<short>( AdaptiveLoopFilter::m_fixedFilterSetCoeff[coeff_idx][i] );
        // In optimized versions, clipping is used only when isNonLinear is true.
        if( linearIndex == 1 )
        {
          clipLuma[offset + i] = rng.getOneOf<short>( { 1024, 128, 64, 32 } );
        }
        else
        {
          clipLuma[offset + i] = INT16_MAX;
        }
      }
    }
  }

  ref->m_filter7x7Blk[linearIndex]( classifier.data(), dstUnitBuf_ref, srcUnitBuf, blkDst, blk, compId,
                                    coeffLuma.data(), clipLuma.data(), clpRng, cs, vbCTUHeight, vbPos );
  opt->m_filter7x7Blk[linearIndex]( classifier.data(), dstUnitBuf_opt, srcUnitBuf, blkDst, blk, compId,
                                    coeffLuma.data(), clipLuma.data(), clpRng, cs, vbCTUHeight, vbPos );

  const ptrdiff_t blkOffset = ptrdiff_t( blkDst.y ) * dstStride + blkDst.x;
  return compare_values_2d( sstm.str(), dst_ref.data() + blkOffset, dst_opt.data() + blkOffset, h, w, dstStride ) &&
         compare_values_1d( sstm.str() + " (whole buffer)", dst_ref.data(), dst_opt.data(),
                            unsigned( dst_ref.size() ) );
}

template<typename G>
static bool check_one_filter5x5Blk( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, int srcStride, int dstStride,
                                    unsigned int w, unsigned int h, int bitDepth, G input_generator,
                                    unsigned int linearIndex )
{
  CHECK( srcStride < w, "SrcStride must be greater than or equal to width." );
  CHECK( dstStride < w, "DstStride must be greater than or equal to width." );

  DimensionGenerator rng;

  // Chroma CTU heights of 128 and 64 luma CTUs in 4:2:0; every block of 32 or more rows crosses a VB, and a block
  // starting 4 rows above the end of a CTU has its first 4 rows on the rows folded at the VB.
  const int vbCTUHeight = rng.getOneOf<int>( { 32, 64 } );
  const int vbPos = vbCTUHeight - ALF_VB_POS_ABOVE_CTUROW_CHMA;
  const int dstX = rng.get( 0, MAX_CU_SIZE, 8 );
  const int dstY = rng.getOneOf<int>( { vbCTUHeight - 4, int( rng.get( 0, MAX_CU_SIZE, 4 ) ) } );

  std::ostringstream sstm;
  sstm << "filter5x5Blk linearIndex=" << linearIndex << " bitDepth=" << bitDepth << " srcStride=" << srcStride
       << " dstStride=" << dstStride << " w=" << w << " h=" << h << " dstY=" << dstY << " vbCTUHeight=" << vbCTUHeight;

  ClpRng clpRng{ bitDepth };

  const Area blk{ 0, 0, w, h };
  const Area blkDst{ dstX, dstY, w, h };

  // Padding to src memory so that the filter can safely index [-2,+2] rows and read 16 samples (AVX2) from the last
  // columns. dst ends after the block: a store past it is caught by the sanitizers, one into the stride by the compare
  // of the whole buffer.
  constexpr int pad = 2;
  std::vector<Pel> src( ( blk.y + h + 2 * pad ) * srcStride + blk.x + 2 * pad + 16 );
  std::vector<Pel> dst_ref( ( blkDst.y + h - 1 ) * dstStride + blkDst.x + w );
  std::vector<Pel> dst_opt( ( blkDst.y + h - 1 ) * dstStride + blkDst.x + w );
  std::generate( src.begin(), src.end(), input_generator );

  Size sz{ w, h };
  AreaBuf<const Pel> areaBufSrc{ src.data() + pad * srcStride + pad, srcStride, sz };
  AreaBuf<Pel> areaBufDst_ref{ dst_ref.data(), dstStride, sz };
  AreaBuf<Pel> areaBufDst_opt{ dst_opt.data(), dstStride, sz };

  XUCache xuCache;
  std::mutex csMutex;
  CodingStructure cs{ xuCache, &csMutex }; // Dummy CodingStructure for filterBlk (unused).

  const ComponentID compId = rng.getOneOf<ComponentID>( { COMP_Cb, COMP_Cr } );
  const ChromaFormat chromaFormat = CHROMA_444;

  // Give all three planes same buffer, as only one of them is active in filterBlk.
  PelUnitBuf dstUnitBuf_ref{ chromaFormat, areaBufDst_ref, areaBufDst_ref, areaBufDst_ref };
  PelUnitBuf dstUnitBuf_opt{ chromaFormat, areaBufDst_opt, areaBufDst_opt, areaBufDst_opt };
  CPelUnitBuf srcUnitBuf{ chromaFormat, areaBufSrc, areaBufSrc, areaBufSrc };

  // Coefficients in the range of the bitstream, one more than MAX_NUM_ALF_CHROMA_COEFF as the SIMD versions load 8.
  InputGenerator<short> coeffGenerator{ 8, /*is_signed=*/true };
  std::vector<short> coeffChroma( MAX_NUM_ALF_CHROMA_COEFF + 1 );
  std::vector<short> clipChroma( MAX_NUM_ALF_CHROMA_COEFF + 1 );
  for( unsigned i = 0; i < MAX_NUM_ALF_CHROMA_COEFF + 1; ++i )
  {
    coeffChroma[i] = coeffGenerator();
    // In optimized versions, clipping is used only when isNonLinear is true.
    if( linearIndex == 1 )
    {
      clipChroma[i] = rng.getOneOf<short>( { short( 1 << bitDepth ), short( 1 << ( bitDepth - 3 ) ),
                                             short( 1 << ( bitDepth - 4 ) ), short( 1 << ( bitDepth - 5 ) ) } );
    }
    else
    {
      clipChroma[i] = INT16_MAX;
    }
  }

  ref->m_filter5x5Blk[linearIndex]( nullptr, dstUnitBuf_ref, srcUnitBuf, blkDst, blk, compId, coeffChroma.data(),
                                    clipChroma.data(), clpRng, cs, vbCTUHeight, vbPos );
  opt->m_filter5x5Blk[linearIndex]( nullptr, dstUnitBuf_opt, srcUnitBuf, blkDst, blk, compId, coeffChroma.data(),
                                    clipChroma.data(), clpRng, cs, vbCTUHeight, vbPos );

  return compare_values_2d( sstm.str(), dst_ref.data(), dst_opt.data(), h + blkDst.y, w, dstStride ) &&
         compare_values_1d( sstm.str() + " (whole buffer)", dst_ref.data(), dst_opt.data(), unsigned( dst_ref.size() ) );
}

static bool check_filter5x5Blk( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, unsigned num_cases, int w, int h )
{
  printf( "Testing AdaptiveLoopFilter::filter5x5Blk w=%d h=%d\n", w, h );

  DimensionGenerator rng;

  for( unsigned linearIndex : { 0, 1 } )
  {
    for( int bitDepth : { 8, 10 } )
    {
      InputGenerator<Pel> g{ unsigned( bitDepth ), /*is_signed=*/false };
      for( unsigned i = 0; i < num_cases; ++i )
      {
        unsigned srcStride = rng.get( w + 16, g_fastUnitTest ? 512 : 8192 );
        unsigned dstStride = rng.get( w, g_fastUnitTest ? 512 : 8192 );

        if( !check_one_filter5x5Blk( ref, opt, srcStride, dstStride, w, h, bitDepth, g, linearIndex ) )
        {
          return false;
        }
      }
    }
  }
  return true;
}

static bool check_filterBlk( AdaptiveLoopFilter* ref, AdaptiveLoopFilter* opt, unsigned num_cases, int w, int h )
{
  printf( "Testing AdaptiveLoopFilter::filterBlk w=%d h=%d\n", w, h );

  DimensionGenerator rng;

  for( unsigned linearIndex : { 0, 1 } )
  {
    InputGenerator<TCoeff> g{ 10, /*is_signed=*/false };
    for( unsigned i = 0; i < num_cases; ++i )
    {
      // Stride is often the width of a video frame, so use the width of 8K as an upper bound.
      unsigned srcStride = rng.get( w + 8, g_fastUnitTest ? 512 : 8192 );
      unsigned dstStride = rng.get( w    , g_fastUnitTest ? 512 : 8192 );

      if( !check_one_filterBlk( ref, opt, srcStride, dstStride, w, h, g, linearIndex ) )
      {
        return false;
      }
    }
  }
  return true;
}

static bool compare_AlfCovariance( const std::string& name, const AlfCovariance& covRef, const AlfCovariance& covOpt )
{
  bool passed = compare_value( name + " pixAcc", covRef.pixAcc, covOpt.pixAcc, alf_float_t( 0 ), alf_float_t( 0 ),
                               alf_float_t( 0 ) );
  passed = compare_values_2d( name + " y", &covRef.y[0][0], &covOpt.y[0][0], covRef.numBins, covRef.numCoeff,
                              MAX_NUM_ALF_LUMA_COEFF, alf_float_t( 0 ), alf_float_t( 0 ), alf_float_t( 0 ) ) &&
           passed;

  for( int b0 = 0; b0 < covRef.numBins; ++b0 )
  {
    for( int b1 = 0; b1 < covRef.numBins; ++b1 )
    {
      passed = compare_values_2d( name + " E b0=" + std::to_string( b0 ) + " b1=" + std::to_string( b1 ),
                                  &covRef.E[b0][b1][0][0], &covOpt.E[b0][b1][0][0], covRef.numCoeff, covRef.numCoeff,
                                  MAX_NUM_ALF_LUMA_COEFF, alf_float_t( 0 ), alf_float_t( 0 ), alf_float_t( 0 ) ) &&
               passed;
    }
  }
  return passed;
}

static bool check_getPreBlkStatsAccum( EncAdaptiveLoopFilter* ref, EncAdaptiveLoopFilter* opt, int filterSize,
                                       int numBins, unsigned num_cases )
{
  std::cout << "Testing EncAdaptiveLoopFilter::getPreBlkStatsAccum" << " filterSize=" << filterSize << " numBins=" << numBins << '\n';

  bool passed = true;

//  DimensionGenerator rng;
  InputGenerator<Pel> g8{ 8, /*is_signed=*/true };
  InputGenerator<Pel> g10{ 10, /*is_signed=*/true };
  FloatGenerator fg( -1000.0f, 1000.0f );
  FloatGenerator fgPix( 0.0f, 1000.0f );

  AlfFilterShape shape( filterSize );
  AlfCovariance covRef;
  AlfCovariance covOpt;
  covRef.create( shape.numCoeff, numBins );
  covOpt.create( shape.numCoeff, numBins );

  static constexpr int MaxAlfNumClippingValues = 4;

  Pel y[4][4];
  std::vector<Pel> e( MaxAlfNumClippingValues * ( MAX_NUM_ALF_LUMA_COEFF << 4 ) );

  for( unsigned i = 0; i < num_cases; ++i )
  {
    covRef.reset();
    covOpt.reset();

    std::generate_n( &y[0][0], 4 * 4, g8 );
    std::generate( e.begin(), e.end(), g10 );

    for( int b = 0; b < numBins; ++b )
    {
      std::generate_n( &covRef.E[b][0][0][0], numBins * MAX_NUM_ALF_LUMA_COEFF * MAX_NUM_ALF_LUMA_COEFF, fg );
    }
    std::generate_n( &covRef.y[0][0], numBins * MAX_NUM_ALF_LUMA_COEFF, fg );

    covRef.pixAcc = fgPix();
    covOpt = covRef;

    ref->m_getPreBlkStatsAccum( covRef, shape, e.data(), y, numBins );
    opt->m_getPreBlkStatsAccum( covOpt, shape, e.data(), y, numBins );

    std::ostringstream sstm;
    sstm << "EncAdaptiveLoopFilter::getPreBlkStatsAccum filterSize=" << filterSize << " numBins=" << numBins;

    passed = compare_AlfCovariance( sstm.str(), covRef, covOpt ) && passed;
  }

  covRef.destroy();
  covOpt.destroy();

  return passed;
}

// For every pattern of equal neighbouring clipping bins: the kernels for equal bins (scalar, and the optimised one where
// it exists) must give exactly the result of the scalar kernel for all bins.
static bool check_getPreBlkStatsAccumEqualBins( EncAdaptiveLoopFilter* ref, EncAdaptiveLoopFilter* opt, int filterSize,
                                                unsigned num_cases )
{
  std::cout << "Testing EncAdaptiveLoopFilter::getPreBlkStatsAccumEqualBins" << " filterSize=" << filterSize << '\n';

  constexpr int numBins = AdaptiveLoopFilter::AlfNumClippingValues;
  constexpr int binSize = MAX_NUM_ALF_LUMA_COEFF << 4;   // Pels of one bin in ELocal
  bool passed = true;

  InputGenerator<Pel> g8{ 8, /*is_signed=*/true };
  InputGenerator<Pel> g10{ 10, /*is_signed=*/true };
  FloatGenerator fg( -1000.0f, 1000.0f );
  FloatGenerator fgPix( 0.0f, 1000.0f );

  AlfFilterShape shape( filterSize );
  AlfCovariance covInit, covRef, covOpt;
  covInit.create( shape.numCoeff, numBins );
  covRef.create( shape.numCoeff, numBins );
  covOpt.create( shape.numCoeff, numBins );

  Pel y[4][4];
  std::vector<Pel> e( numBins * binSize );

  for( int equalBinsMask = 1; equalBinsMask < ( 1 << ( numBins - 1 ) ); equalBinsMask++ )
  {
    for( unsigned i = 0; i < num_cases; ++i )
    {
      std::generate_n( &y[0][0], 4 * 4, g8 );
      std::generate( e.begin(), e.end(), g10 );
      for( int b = 0; b + 1 < numBins; b++ )
      {
        if( ( equalBinsMask >> b ) & 1 )
        {
          std::copy_n( &e[b * binSize], binSize, &e[( b + 1 ) * binSize] );   // whole bin, centre row included
        }
      }

      for( int b = 0; b < numBins; ++b )
      {
        std::generate_n( &covInit.E[b][0][0][0], numBins * MAX_NUM_ALF_LUMA_COEFF * MAX_NUM_ALF_LUMA_COEFF, fg );
      }
      std::generate_n( &covInit.y[0][0], numBins * MAX_NUM_ALF_LUMA_COEFF, fg );
      covInit.pixAcc = fgPix();

      std::ostringstream sstm;
      sstm << "EncAdaptiveLoopFilter::getPreBlkStatsAccumEqualBins filterSize=" << filterSize << " mask=" << equalBinsMask;

      covRef = covInit;
      ref->m_getPreBlkStatsAccum( covRef, shape, e.data(), y, numBins );

      for( EncAdaptiveLoopFilter* alf : { ref, opt } )
      {
        if( alf->m_getPreBlkStatsAccumEqualBins )
        {
          covOpt = covInit;
          alf->m_getPreBlkStatsAccumEqualBins( covOpt, shape, e.data(), y, equalBinsMask );
          passed = compare_AlfCovariance( sstm.str() + ( alf == ref ? " scalar" : " opt" ), covRef, covOpt ) && passed;
        }
      }
    }
  }

  covInit.destroy();
  covRef.destroy();
  covOpt.destroy();

  return passed;
}

// The linear statistics inputs of a 4x4 block, for each filter shape and transposeIdx: random 10-bit samples, and samples
// over the whole 16-bit range, where the sums wrap.
static bool check_getLinBlkInputs( EncAdaptiveLoopFilter* ref, EncAdaptiveLoopFilter* opt, int filterSize, unsigned num_cases )
{
  std::cout << "Testing EncAdaptiveLoopFilter::getLinBlkInputs filterSize=" << filterSize << '\n';

  const int halfFilterLength = filterSize >> 1;
  constexpr int binSize = MAX_NUM_ALF_LUMA_COEFF << 4;   // Pels of the first bin in ELocal
  bool passed = true;

  InputGenerator<Pel> g10{ 10, /*is_signed=*/false };
  InputGenerator<Pel> g16{ 16, /*is_signed=*/true };
  DimensionGenerator rng;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    InputGenerator<Pel>& g = i & 1 ? g16 : g10;
    // the block at ( halfFilterLength, halfFilterLength ) with its filter margin
    const int recStride = rng.get( 4 + 2 * halfFilterLength, 64 );
    const int orgStride = rng.get( 4, 64 );
    std::vector<Pel> rec( recStride * ( 4 + 2 * halfFilterLength ) );
    std::vector<Pel> org( orgStride * 4 );
    std::generate( rec.begin(), rec.end(), g );
    std::generate( org.begin(), org.end(), g );
    const Pel* block = rec.data() + halfFilterLength * recStride + halfFilterLength;

    for( int transposeIdx = 0; transposeIdx < 4; transposeIdx++ )
    {
      std::vector<Pel> eRef( binSize, 0 ), eOpt( binSize, 0 );
      Pel yRef[4][4], yOpt[4][4];
      ref->m_getLinBlkInputs( eRef.data(), yRef, org.data(), orgStride, block, recStride, halfFilterLength, transposeIdx );
      opt->m_getLinBlkInputs( eOpt.data(), yOpt, org.data(), orgStride, block, recStride, halfFilterLength, transposeIdx );

      std::ostringstream sstm;
      sstm << "EncAdaptiveLoopFilter::getLinBlkInputs filterSize=" << filterSize << " transposeIdx=" << transposeIdx;
      passed = compare_values_1d( sstm.str() + " ELocal", eRef.data(), eOpt.data(), binSize ) && passed;
      passed = compare_values_1d( sstm.str() + " yLocal", &yRef[0][0], &yOpt[0][0], 16 ) && passed;
    }
  }
  return passed;
}

static bool test_EncAdaptiveLoopFilter( unsigned num_cases )
{
  EncAdaptiveLoopFilter ref( /*enableOpt=*/false );
  EncAdaptiveLoopFilter opt( /*enableOpt=*/true );
  bool passed = true;

  for( int filterSize : { 5, 7 } )
  {
    passed = check_getLinBlkInputs( &ref, &opt, filterSize, num_cases ) && passed;
  }

  for( int numBin : { 1, AdaptiveLoopFilter::AlfNumClippingValues } )
  {
    for( int filterSize : { 5, 7 } )
    {
      passed = check_getPreBlkStatsAccum( &ref, &opt, filterSize, numBin, num_cases ) && passed;
    }
  }
  for( int filterSize : { 5, 7 } )
  {
    passed = check_getPreBlkStatsAccumEqualBins( &ref, &opt, filterSize, num_cases ) && passed;
  }

  return passed;
}

static bool test_AdaptiveLoopFilter()
{
  AdaptiveLoopFilter ref{ /*enableOpt=*/false };
  AdaptiveLoopFilter opt{ /*enableOpt=*/true };

  unsigned num_cases = NUM_CASES;
  bool passed = true;

  passed = test_EncAdaptiveLoopFilter( num_cases ) && passed;
  passed = check_deriveClassificationBlk( &ref, &opt ) && passed;
  passed = check_filterBlkCcAlf( &ref, &opt ) && passed;

  for( unsigned w : { 8, 16, 32, 48, 64, 128 } )
  {
    for( unsigned h : { 8, 16, 24, 32, 64, 112, 128 } )
    {
      passed = check_filterBlk( &ref, &opt, num_cases, w, h ) && passed;
    }
  }

  for( unsigned w : { 4, 8, 12, 16, 32, 64 } )
  {
    for( unsigned h : { 4, 8, 16, 32, 64 } )
    {
      passed = check_filter5x5Blk( &ref, &opt, num_cases, w, h ) && passed;
    }
  }

  return passed;
}
#endif // ENABLE_SIMD_OPT_ALF

#if ENABLE_SIMD_OPT_SAO

// SampleAdaptiveOffset::offsetBlock is protected: a subclass to reach it
struct SaoOffsetBlockAccess : public SampleAdaptiveOffset
{
  explicit SaoOffsetBlockAccess( bool enableOpt ) : SampleAdaptiveOffset( enableOpt ) {}
  using SampleAdaptiveOffset::offsetBlock;
};

// offsetBlock for every SAO type, availability mask and block width offsetCTU can pass (multiples of 4, picture-edge
// CTUs included), samples with a one-sample border of valid values (the edge classes
// read it), offsets as the encoder's (edge class 0 offset 0; band offset nonzero only in the four bands from startIdx);
// the whole block compared, positions the C code leaves alone included (they must keep their samples), not the rest of
// the rows (the SSE kernel stores whole vectors past a block width that is not a multiple of 8: the picture margin at
// picture-edge CTUs).
static bool check_SAOoffsetBlock( SaoOffsetBlockAccess* ref, SaoOffsetBlockAccess* opt, int bd )
{
  printf( "Testing SampleAdaptiveOffset::offsetBlock %d-bit\n", bd );
  DimensionGenerator  rng;
  InputGenerator<Pel> samples{ unsigned( bd ), /*is_signed=*/false };
  const ClpRng        clpRng{ bd };
  const int           maxOffset = SampleAdaptiveOffset::getMaxOffsetQVal( bd ) << std::max( bd - 10, 0 );

  for( int typeIdx = 0; typeIdx < 5; typeIdx++ )
  {
    for( int availMask = 0; availMask < 256; availMask++ )
    {
#if !defined( TARGET_SIMD_ARM )
      // the SSE kernel's diagonal classes assume the masks deriveLoopFilterBoundaryAvailibility can give (raster
      // slices, tiles: the CTUs between the current one and a neighbour of its slice / tile in raster order, or inside
      // the tile rectangle, are there too); the NEON kernel matches the C code on every mask
      auto has = [availMask]( int bits ) { return ( availMask & bits ) == bits; };
      if( ( has( AboveLeftAvail ) && !has( AboveAvail | LeftAvail ) )
          || ( has( BelowRightAvail ) && !has( BelowAvail | RightAvail ) )
          || ( has( AboveAvail | RightAvail ) && !has( AboveRightAvail ) )
          || ( has( BelowAvail | LeftAvail ) && !has( BelowLeftAvail ) ) )
      {
        continue;
      }
#endif
      for( int width : { 4, 8, 12, 16, 20, 24, 36, 64, 128 } )
      {
        const int height = rng.getOneOf<int>( { 4, 8, 12, 16, 32, 64 } );
        // strides past the width rounded up to 16, in steps of 8 samples (16 bytes: the SSE kernel's stores are
        // aligned), as a picture's; the source padded by 16 samples (the SSE kernel reads whole vectors past the block)
        const ptrdiff_t srcStride = ( ( width + 2 + 15 ) & ~15 ) + 8 * rng.get( 0, 2 );
        const ptrdiff_t resStride = ( ( width + 15 ) & ~15 ) + 8 * rng.get( 0, 2 );
        std::vector<Pel> src( srcStride * ( height + 2 ) + 16 );
        std::generate( src.begin(), src.end(), samples );
        if( availMask & 1 )
        {
          // runs of one value (edge class 0, band offset in one band)
          const Pel value = Pel( rng.get( 0, ( 1 << bd ) - 1 ) );
          std::fill( src.begin() + srcStride, src.begin() + srcStride + width / 2, value );
        }
        // the destination holds the block's own samples before SAO, as in offsetCTU (the SSE kernel stores them back,
        // unchanged, at positions the C code skips)
        std::vector<Pel> resRef( resStride * height, 0x5a5a );
        for( int y = 0; y < height; y++ )
        {
          std::copy_n( src.data() + ( y + 1 ) * srcStride + 1, width, resRef.data() + y * resStride );
        }
        std::vector<Pel> resOpt = resRef;

        int offset[MAX_NUM_SAO_CLASSES] = { 0 };
        const int startIdx = rng.get( 0, MAX_NUM_SAO_CLASSES - 1 );
        for( int k = 0; k < 4; k++ )
        {
          const int value = int( rng.get( 0, 2 * maxOffset ) ) - maxOffset;
          if( typeIdx == SAO_TYPE_BO )
          {
            offset[( startIdx + k ) % MAX_NUM_SAO_CLASSES] = value;
          }
          else
          {
            offset[k < 2 ? k : k + 1] = value;   // edge classes -2, -1, 1, 2; class 0 keeps 0
          }
        }
        // the sign lines as SampleAdaptiveOffset::init sizes them (the CTU width + 1; the SSE kernel reads and writes
        // whole vectors of them)
        std::vector<int8_t> signRef1( 256 ), signRef2( 256 ), signOpt1( 256 ), signOpt2( 256 );
        const Pel* srcBlk = src.data() + srcStride + 1;
        ref->offsetBlock( bd, clpRng, typeIdx, offset, startIdx, srcBlk, resRef.data(), srcStride, resStride, width,
                          height, uint8_t( availMask ), signRef1, signRef2 );
        opt->offsetBlock( bd, clpRng, typeIdx, offset, startIdx, srcBlk, resOpt.data(), srcStride, resStride, width,
                          height, uint8_t( availMask ), signOpt1, signOpt2 );

        std::ostringstream sstm;
        sstm << "offsetBlock type=" << typeIdx << " availMask=" << availMask << " " << width << "x" << height
             << " startIdx=" << startIdx;
        for( int y = 0; y < height; y++ )
        {
          if( !compare_values_1d( sstm.str(), resRef.data() + y * resStride, resOpt.data() + y * resStride, width ) )
          {
            return false;
          }
        }
      }
    }
  }
  return true;
}


template<typename G>
static bool check_SAOcalcSaoStatisticsBo( SampleAdaptiveOffset* ref, SampleAdaptiveOffset* opt, int bd, G src_generator,
                                          G org_generator )
{
  bool passed = true;
  const unsigned blk_size = MAX_CU_SIZE * MAX_CU_SIZE;
  const int srcStride = MAX_CU_SIZE;
  const int orgStride = MAX_CU_SIZE;
  std::vector<Pel> srcBlk( blk_size );
  std::vector<Pel> orgBlk( blk_size );
  std::vector<int64_t> countRef( NUM_SAO_BO_CLASSES );
  std::vector<int64_t> diffRef( NUM_SAO_BO_CLASSES );
  std::vector<int64_t> countOpt( NUM_SAO_BO_CLASSES );
  std::vector<int64_t> diffOpt( NUM_SAO_BO_CLASSES );

  std::ostringstream sstm_test;
  sstm_test << "SampleAdaptiveOffset::calcSaoStatisticsBo " << bd << " bit";
  std::cout << "Testing " << sstm_test.str() << '\n';

  // widths 8, 24 and 40 leave samples beyond the last whole 16 (8: all of them)
  for( unsigned width : { 8, 24, 32, 40, 64, 128 } )
  {
    for( unsigned height : { 32, 64, 128 } )
    {
      std::generate( srcBlk.begin(), srcBlk.end(), src_generator );
      std::generate( orgBlk.begin(), orgBlk.end(), org_generator );

      for( int skipLinesX : { 0, 3, 5 } )
      {
        for( int skipLinesY : { 0, 2, 4 } )
        {
          // endX is the same, or -3, or -5 of the width.
          int endX = width - skipLinesX;
          // endY is the same, or -2, or -4 of the height.
          int endY = height - skipLinesY;

          std::fill( countRef.begin(), countRef.end(), 0 );
          std::fill( diffRef.begin(), diffRef.end(), 0 );
          std::fill( countOpt.begin(), countOpt.end(), 0 );
          std::fill( diffOpt.begin(), diffOpt.end(), 0 );

          ref->calcSaoStatisticsBo( width, endX, endY, srcBlk.data(), orgBlk.data(), srcStride, orgStride, bd,
                                    countRef.data(), diffRef.data() );
          opt->calcSaoStatisticsBo( width, endX, endY, srcBlk.data(), orgBlk.data(), srcStride, orgStride, bd,
                                    countOpt.data(), diffOpt.data() );

          std::ostringstream sstm_subtest;
          sstm_subtest << sstm_test.str() << " width=" << width << " endX=" << endX << " endY=" << endY;

          passed =
              compare_values_1d( sstm_subtest.str(), countRef.data(), countOpt.data(), NUM_SAO_BO_CLASSES ) && passed;
          passed =
              compare_values_1d( sstm_subtest.str(), diffRef.data(), diffOpt.data(), NUM_SAO_BO_CLASSES ) && passed;
        }
      }
    }
  }
  return passed;
}

template<typename G>
static bool check_SAOcalcSaoStatisticsEo0( SampleAdaptiveOffset* ref, SampleAdaptiveOffset* opt, int bd,
                                           G src_generator, G org_generator, int orgStrideExtra = 0 )
{
  bool passed = true;
  const int margin = 1; // calcSaoStatisticsEo0 reads one sample left/right of [0, width)

  std::ostringstream sstm_test;
  sstm_test << "SampleAdaptiveOffset::calcSaoStatisticsEo0 " << bd << " bit";
  std::cout << "Testing " << sstm_test.str() << '\n';

  for( unsigned width : { 15, 16, 17, 24, 31, 32, 33, 63, 64, 65, 128 } )
  {
    const int srcStride = width + 2 * margin;
    const int orgStride = width + orgStrideExtra;
    // extra row keeps the final row-pointer increment within the allocation
    std::vector<Pel> srcBlk( srcStride * ( MAX_CU_SIZE + 1 ) );
    std::vector<Pel> orgBlk( orgStride * ( MAX_CU_SIZE + 1 ) );

    for( unsigned endY : { 1u, 2u, (unsigned)( MAX_CU_SIZE / 2 ), (unsigned)MAX_CU_SIZE } )
    {
      for( int startX : { 0, 1 } )
      {
        for( int naRight : { 0, 1, 3, 5, 7, 8 } )
        {
          if( naRight >= (int)width - startX )
          {
            continue;
          }

          std::generate( srcBlk.begin(), srcBlk.end(), src_generator );
          std::generate( orgBlk.begin(), orgBlk.end(), org_generator );

          const int endX = width - naRight;

          std::vector<int64_t> countRef( NUM_SAO_EO_CLASSES, 0 );
          std::vector<int64_t> diffRef( NUM_SAO_EO_CLASSES, 0 );
          std::vector<int64_t> countOpt( NUM_SAO_EO_CLASSES, 0 );
          std::vector<int64_t> diffOpt( NUM_SAO_EO_CLASSES, 0 );

          ref->calcSaoStatisticsEo0( width, startX, endX, endY, srcBlk.data() + margin, orgBlk.data(), srcStride,
                                     orgStride, countRef.data(), diffRef.data() );
          opt->calcSaoStatisticsEo0( width, startX, endX, endY, srcBlk.data() + margin, orgBlk.data(), srcStride,
                                     orgStride, countOpt.data(), diffOpt.data() );

          std::ostringstream sstm_subtest;
          sstm_subtest << sstm_test.str() << " width=" << width << " startX=" << startX << " endX=" << endX
                       << " endY=" << endY;

          passed = compare_values_1d( sstm_subtest.str(), countRef.data(), countOpt.data(), NUM_SAO_EO_CLASSES ) &&
                   passed;
          passed = compare_values_1d( sstm_subtest.str(), diffRef.data(), diffOpt.data(), NUM_SAO_EO_CLASSES ) &&
                   passed;

          // independent check: the bins must account for exactly the classified rectangle
          int64_t countTotal = 0, diffTotal = 0;
          for( int i = 0; i < NUM_SAO_EO_CLASSES; i++ )
          {
            countTotal += countOpt[i];
            diffTotal += diffOpt[i];
          }
          int64_t expectedDiff = 0;
          for( unsigned y = 0; y < endY; y++ )
          {
            for( int x = startX; x < endX; x++ )
            {
              expectedDiff += orgBlk[y * orgStride + x] - srcBlk[margin + y * srcStride + x];
            }
          }
          const int64_t expectedCount[1] = { (int64_t)( endX - startX ) * endY };
          const int64_t expectedDiffArr[1] = { expectedDiff };
          passed = compare_values_1d( sstm_subtest.str() + " count total", expectedCount, &countTotal, 1 ) && passed;
          passed = compare_values_1d( sstm_subtest.str() + " diff total", expectedDiffArr, &diffTotal, 1 ) && passed;
        }
      }
    }
  }
  return passed;
}

template<typename G>
static bool check_SAOcalcSaoStatisticsEo90( SampleAdaptiveOffset* ref, SampleAdaptiveOffset* opt, int bd,
                                            G src_generator, G org_generator )
{
  bool passed = true;
  const int margin = 1; // one row of margin above the first processed row and below the last

  std::ostringstream sstm_test;
  sstm_test << "SampleAdaptiveOffset::calcSaoStatisticsEo90 " << bd << " bit";
  std::cout << "Testing " << sstm_test.str() << '\n';

  for( unsigned width : { 15, 16, 17, 24, 31, 32, 33, 63, 64, 65, 128 } )
  {
    const int srcStride = width;
    const int orgStride = width;
    std::vector<Pel> srcBlk( srcStride * ( MAX_CU_SIZE + 2 ) );
    std::vector<Pel> orgBlk( orgStride * MAX_CU_SIZE );
    std::vector<int8_t> signUpLineRef( width ), signUpLineOpt( width );

    for( unsigned endY : { 1u, 2u, (unsigned)( MAX_CU_SIZE / 2 ), (unsigned)MAX_CU_SIZE } )
    {
      for( int startY : { 0, 1 } )
      {
        if( (unsigned)startY >= endY )
        {
          continue;
        }
        for( int naRight : { 0, 1, 3, 5, 7, 8 } )
        {
          if( naRight >= (int)width )
          {
            continue;
          }

          std::generate( srcBlk.begin(), srcBlk.end(), src_generator );
          std::generate( orgBlk.begin(), orgBlk.end(), org_generator );

          const int endX = width - naRight;

          std::vector<int64_t> countRef( NUM_SAO_EO_CLASSES, 0 );
          std::vector<int64_t> diffRef( NUM_SAO_EO_CLASSES, 0 );
          std::vector<int64_t> countOpt( NUM_SAO_EO_CLASSES, 0 );
          std::vector<int64_t> diffOpt( NUM_SAO_EO_CLASSES, 0 );

          Pel* srcPtr = srcBlk.data() + margin * srcStride;
          ref->calcSaoStatisticsEo90( width, endX, startY, endY, srcPtr, orgBlk.data(), srcStride, orgStride,
                                       countRef.data(), diffRef.data(), signUpLineRef.data() );
          opt->calcSaoStatisticsEo90( width, endX, startY, endY, srcPtr, orgBlk.data(), srcStride, orgStride,
                                       countOpt.data(), diffOpt.data(), signUpLineOpt.data() );

          std::ostringstream sstm_subtest;
          sstm_subtest << sstm_test.str() << " width=" << width << " endX=" << endX << " startY=" << startY
                       << " endY=" << endY;

          passed = compare_values_1d( sstm_subtest.str(), countRef.data(), countOpt.data(), NUM_SAO_EO_CLASSES ) &&
                   passed;
          passed = compare_values_1d( sstm_subtest.str(), diffRef.data(), diffOpt.data(), NUM_SAO_EO_CLASSES ) &&
                   passed;
        }
      }
    }
  }
  return passed;
}

template<typename G>
static bool check_SAOcalcSaoStatisticsEo135( SampleAdaptiveOffset* ref, SampleAdaptiveOffset* opt, int bd,
                                             G src_generator, G org_generator )
{
  bool passed = true;
  const int margin = 1; // one column of margin left/right, one row of margin above/below

  std::ostringstream sstm_test;
  sstm_test << "SampleAdaptiveOffset::calcSaoStatisticsEo135 " << bd << " bit";
  std::cout << "Testing " << sstm_test.str() << '\n';

  for( unsigned width : { 15, 16, 17, 24, 31, 32, 33, 63, 64, 65, 128 } )
  {
    const int srcStride = width + 2 * margin;
    const int orgStride = width;
    std::vector<Pel> srcBlk( srcStride * ( MAX_CU_SIZE + 2 ) );
    std::vector<Pel> orgBlk( orgStride * MAX_CU_SIZE );
    // the scalar reference writes signDownLine[endX]
    std::vector<int8_t> signUpLineRef( width + 1, 0 ), signUpLineOpt( width + 1, 0 );
    std::vector<int8_t> signDownLineRef( width + 1, 0 ), signDownLineOpt( width + 1, 0 );

    for( unsigned endY : { 2u, 3u, (unsigned)( MAX_CU_SIZE / 2 ), (unsigned)MAX_CU_SIZE } )
    {
      for( int startX : { 0, 1 } )
      {
        for( int naRight : { 0, 1, 3, 5, 7, 8 } )
        {
          if( naRight >= (int)width - startX )
          {
            continue;
          }

          std::generate( srcBlk.begin(), srcBlk.end(), src_generator );
          std::generate( orgBlk.begin(), orgBlk.end(), org_generator );

          const int endX = width - naRight;
          Pel* srcPtr    = srcBlk.data() + margin * srcStride + margin;

          // initialize the upper diagonal signs as getBlkStats does
          for( int x = startX; x <= endX; x++ )
          {
            const int8_t v   = (int8_t)sgn( srcPtr[x] - srcPtr[x - 1 - srcStride] );
            signUpLineRef[x] = v;
            signUpLineOpt[x] = v;
          }

          // seeded non-zero so a kernel that overwrites instead of accumulating onto the caller's
          // first-row totals (the real contract) would diverge from the reference, not just match it
          const std::vector<int64_t> countSeed{ 10, 20, 30, 40, 50 };
          const std::vector<int64_t> diffSeed{ 101, -202, 303, -404, 505 };
          std::vector<int64_t> countRefBase = countSeed, diffRefBase = diffSeed;
          std::vector<int64_t> countOptBase = countSeed, diffOptBase = diffSeed;

          // pass bin-2 pointers, matching getBlkStats
          ref->calcSaoStatisticsEo135( width, startX, endX, endY, srcPtr, orgBlk.data(), srcStride, orgStride,
                                        countRefBase.data() + 2, diffRefBase.data() + 2, signUpLineRef.data(),
                                        signDownLineRef.data() );
          opt->calcSaoStatisticsEo135( width, startX, endX, endY, srcPtr, orgBlk.data(), srcStride, orgStride,
                                        countOptBase.data() + 2, diffOptBase.data() + 2, signUpLineOpt.data(),
                                        signDownLineOpt.data() );

          std::ostringstream sstm_subtest;
          sstm_subtest << sstm_test.str() << " width=" << width << " startX=" << startX << " endX=" << endX
                       << " endY=" << endY;

          passed = compare_values_1d( sstm_subtest.str(), countRefBase.data(), countOptBase.data(),
                                       NUM_SAO_EO_CLASSES ) && passed;
          passed = compare_values_1d( sstm_subtest.str(), diffRefBase.data(), diffOptBase.data(),
                                       NUM_SAO_EO_CLASSES ) && passed;
        }
      }
    }
  }
  return passed;
}

template<typename G>
static bool check_SAOcalcSaoStatisticsEo45( SampleAdaptiveOffset* ref, SampleAdaptiveOffset* opt, int bd,
                                            G src_generator, G org_generator )
{
  bool passed = true;
  const int margin = 1; // one column of margin left/right, one row of margin above/below

  std::ostringstream sstm_test;
  sstm_test << "SampleAdaptiveOffset::calcSaoStatisticsEo45 " << bd << " bit";
  std::cout << "Testing " << sstm_test.str() << '\n';

  for( unsigned width : { 15, 16, 17, 24, 31, 32, 33, 63, 64, 65, 128 } )
  {
    const int srcStride = width + 2 * margin;
    const int orgStride = width;
    std::vector<Pel> srcBlk( srcStride * ( MAX_CU_SIZE + 2 ) );
    std::vector<Pel> orgBlk( orgStride * MAX_CU_SIZE );
    // allow signUpLine[-1], matching getBlkStats
    std::vector<int8_t> signUpLineRefBase( width + 2, 0 ), signUpLineOptBase( width + 2, 0 );

    for( unsigned endY : { 2u, 3u, (unsigned)( MAX_CU_SIZE / 2 ), (unsigned)MAX_CU_SIZE } )
    {
      for( int startX : { 0, 1 } )
      {
        for( int naRight : { 0, 1, 3, 5, 7, 8 } )
        {
          if( naRight >= (int)width - startX )
          {
            continue;
          }

          std::generate( srcBlk.begin(), srcBlk.end(), src_generator );
          std::generate( orgBlk.begin(), orgBlk.end(), org_generator );

          const int endX = width - naRight;
          Pel* srcPtr    = srcBlk.data() + margin * srcStride + margin;

          // initialize the upper diagonal signs as getBlkStats does
          for( int x = startX - 1; x < endX; x++ )
          {
            const int8_t v           = (int8_t)sgn( srcPtr[x] - srcPtr[x + 1 - srcStride] );
            signUpLineRefBase[x + 1] = v;
            signUpLineOptBase[x + 1] = v;
          }

          // seeded non-zero so a kernel that overwrites instead of accumulating onto the caller's
          // first-row totals (the real contract) would diverge from the reference, not just match it
          const std::vector<int64_t> countSeed{ 10, 20, 30, 40, 50 };
          const std::vector<int64_t> diffSeed{ 101, -202, 303, -404, 505 };
          std::vector<int64_t> countRefBase = countSeed, diffRefBase = diffSeed;
          std::vector<int64_t> countOptBase = countSeed, diffOptBase = diffSeed;

          ref->calcSaoStatisticsEo45( width, startX, endX, endY, srcPtr, orgBlk.data(), srcStride, orgStride,
                                       countRefBase.data() + 2, diffRefBase.data() + 2, signUpLineRefBase.data() + 1 );
          opt->calcSaoStatisticsEo45( width, startX, endX, endY, srcPtr, orgBlk.data(), srcStride, orgStride,
                                       countOptBase.data() + 2, diffOptBase.data() + 2, signUpLineOptBase.data() + 1 );

          std::ostringstream sstm_subtest;
          sstm_subtest << sstm_test.str() << " width=" << width << " startX=" << startX << " endX=" << endX
                       << " endY=" << endY;

          passed = compare_values_1d( sstm_subtest.str(), countRefBase.data(), countOptBase.data(),
                                       NUM_SAO_EO_CLASSES ) && passed;
          passed = compare_values_1d( sstm_subtest.str(), diffRefBase.data(), diffOptBase.data(),
                                       NUM_SAO_EO_CLASSES ) && passed;
        }
      }
    }
  }
  return passed;
}

static bool test_SampleAdaptiveOffset()
{
  SampleAdaptiveOffset ref{ false };
  SampleAdaptiveOffset opt{ true };

  bool passed = true;

  for( unsigned bd : { 8, 10 } )
  {
    ConstantGenerator<Pel> max_gen{ Pel( ( 1 << bd ) - 1 ) };
    ConstantGenerator<Pel> min_gen{ 0 };
    InputGenerator<Pel> rand_gen{ bd, /*is_signed=*/false };

    passed = check_SAOcalcSaoStatisticsBo( &ref, &opt, bd, max_gen, min_gen ) && passed;
    passed = check_SAOcalcSaoStatisticsBo( &ref, &opt, bd, min_gen, max_gen ) && passed;
    passed = check_SAOcalcSaoStatisticsBo( &ref, &opt, bd, rand_gen, rand_gen ) && passed;
    // samples in the four lowest bands: long runs of the same band
    InputGenerator<Pel> low_gen{ bd - 3, /*is_signed=*/false };
    passed = check_SAOcalcSaoStatisticsBo( &ref, &opt, bd, low_gen, rand_gen ) && passed;

    passed = check_SAOcalcSaoStatisticsEo0( &ref, &opt, bd, max_gen, min_gen ) && passed;
    passed = check_SAOcalcSaoStatisticsEo0( &ref, &opt, bd, min_gen, max_gen ) && passed;
    passed = check_SAOcalcSaoStatisticsEo0( &ref, &opt, bd, rand_gen, rand_gen ) && passed;
    passed = check_SAOcalcSaoStatisticsEo0( &ref, &opt, bd, rand_gen, rand_gen, /*orgStrideExtra=*/4 ) && passed;

    passed = check_SAOcalcSaoStatisticsEo90( &ref, &opt, bd, max_gen, min_gen ) && passed;
    passed = check_SAOcalcSaoStatisticsEo90( &ref, &opt, bd, min_gen, max_gen ) && passed;
    passed = check_SAOcalcSaoStatisticsEo90( &ref, &opt, bd, rand_gen, rand_gen ) && passed;

    passed = check_SAOcalcSaoStatisticsEo135( &ref, &opt, bd, max_gen, min_gen ) && passed;
    passed = check_SAOcalcSaoStatisticsEo135( &ref, &opt, bd, min_gen, max_gen ) && passed;
    passed = check_SAOcalcSaoStatisticsEo135( &ref, &opt, bd, rand_gen, rand_gen ) && passed;

    passed = check_SAOcalcSaoStatisticsEo45( &ref, &opt, bd, max_gen, min_gen ) && passed;
    passed = check_SAOcalcSaoStatisticsEo45( &ref, &opt, bd, min_gen, max_gen ) && passed;
    passed = check_SAOcalcSaoStatisticsEo45( &ref, &opt, bd, rand_gen, rand_gen ) && passed;
  }

  SaoOffsetBlockAccess refApply{ false };
  SaoOffsetBlockAccess optApply{ true };
  for( int bd : { 8, 10, 12 } )
  {
    passed = check_SAOoffsetBlock( &refApply, &optApply, bd ) && passed;
  }

  return passed;
}

#endif // ENABLE_SIMD_OPT_SAO

#if ENABLE_SIMD_DBLF


static bool check_xFilteringPandQ( LoopFilter& ref, LoopFilter& opt,
                                   const std::vector<Pel>& input,
                                   ptrdiff_t step, ptrdiff_t offset, int nP, int nQ, int tc )
{
  const ptrdiff_t stride = 32;
  std::vector<Pel> buf_ref  = input;
  std::vector<Pel> buf_neon = input;

  // Horizontal (step==1): boundary at row 8, col 0  -- needs rows [0..15]
  // Vertical   (step==stride): boundary at row 0, col 8 -- needs cols [0..16]
  ptrdiff_t src_idx = ( step == 1 ) ? 8 * stride : 8;

  ref.xFilteringPandQ( buf_ref.data() + src_idx, step, offset, nP, nQ, tc );
  opt.xFilteringPandQ( buf_neon.data() + src_idx, step, offset, nP, nQ, tc );

  std::ostringstream ctx;
  ctx << "xFilteringPandQ step=" << step << " offset=" << offset
      << " nP=" << nP << " nQ=" << nQ << " tc=" << tc;
  return compare_values_1d( ctx.str(), buf_ref.data(), buf_neon.data(), (unsigned)input.size() );
}

static bool test_LoopFilterPandQ()
{
  printf( "Testing LoopFilter::xFilteringPandQ\n" );

  LoopFilter ref( /*enableOpt=*/false );
  LoopFilter opt( /*enableOpt=*/true );

  const ptrdiff_t stride   = 32;
  const int       buf_rows = 20;
  const int       buf_size = buf_rows * stride;
  bool            passed   = true;

  const int nP_vals[] = { 3, 3, 5, 5, 5, 7, 7, 7 };
  const int nQ_vals[] = { 5, 7, 3, 5, 7, 3, 5, 7 };

  // --- Deterministic edge vectors (always run, even in fast mode) ---
  std::vector<Pel> buf_zero( buf_size, 0 );
  std::vector<Pel> buf_max ( buf_size, 1023 );
  std::vector<Pel> buf_alt ( buf_size );
  for( int i = 0; i < buf_size; i++ ) buf_alt[i] = ( i & 1 ) ? 1023 : 0;

  struct { const std::vector<Pel>* buf; int tc; } fixed[] = {
    { &buf_zero, 16 },  // all-zero, mid tc
    { &buf_max,  16 },  // all-max, mid tc
    { &buf_alt,  16 },  // alternating, mid tc
    { &buf_alt,   1 },  // alternating, tc=1 (minimum)
    { &buf_zero, 32 },  // all-zero,    tc=32 (maximum)
  };

  for( auto& f : fixed )
  {
    for( int k = 0; k < 8; ++k )
    {
      int nP = nP_vals[k], nQ = nQ_vals[k];
      passed = check_xFilteringPandQ( ref, opt, *f.buf, 1,      stride, nP, nQ, f.tc ) && passed;
      passed = check_xFilteringPandQ( ref, opt, *f.buf, stride, 1,      nP, nQ, f.tc ) && passed;
    }
  }

  // --- Random cases ---
  InputGenerator<Pel> gen{ 10, /*is_signed=*/false };
  unsigned num_cases = g_fastUnitTest ? 10 : NUM_CASES;

  for( unsigned i = 0; i < num_cases; ++i )
  {
    int tc = 1 + ( rand() & 0x1f );
    std::vector<Pel> buf_rand( buf_size );
    std::generate( buf_rand.begin(), buf_rand.end(), gen );

    for( int k = 0; k < 8; ++k )
    {
      int nP = nP_vals[k], nQ = nQ_vals[k];
      passed = check_xFilteringPandQ( ref, opt, buf_rand, 1,      stride, nP, nQ, tc ) && passed;
      passed = check_xFilteringPandQ( ref, opt, buf_rand, stride, 1,      nP, nQ, tc ) && passed;
    }
  }
  return passed;
}

// Filters one 4-line luma edge segment of a 32 x 20 buffer with both kernels, in every combination of edge direction,
// strong / weak and second-P / second-Q flags, and compares the whole buffer (writes outside p3..q3 included).
static bool check_xPelFilterLuma( LoopFilter& ref, LoopFilter& opt, const std::vector<Pel>& input, int tc, int bd )
{
  const ptrdiff_t stride = 32;
  const ClpRng    clpRng{ bd };
  bool            passed = true;
  for( int vertical = 0; vertical < 2; vertical++ )
  {
    // vertical edge: lines are rows 6..9, the edge before column 12; horizontal: lines are columns 12..15, edge before row 8
    const ptrdiff_t step   = vertical ? stride : 1;
    const ptrdiff_t offset = vertical ? 1 : stride;
    const ptrdiff_t pos    = vertical ? 6 * stride + 12 : 8 * stride + 12;
    for( int flags = 0; flags < 8; flags++ )
    {
      const bool       sw = flags & 1, secondP = flags & 2, secondQ = flags & 4;
      std::vector<Pel> buf_ref = input;
      std::vector<Pel> buf_opt = input;
      ref.xPelFilterLuma( buf_ref.data() + pos, step, offset, tc, sw, 10 * tc, secondP, secondQ, clpRng );
      opt.xPelFilterLuma( buf_opt.data() + pos, step, offset, tc, sw, 10 * tc, secondP, secondQ, clpRng );

      std::ostringstream ctx;
      ctx << "xPelFilterLuma vertical=" << vertical << " sw=" << sw << " secondP=" << secondP << " secondQ=" << secondQ
          << " tc=" << tc << " bd=" << bd;
      passed = compare_values_1d( ctx.str(), buf_ref.data(), buf_opt.data(), (unsigned) input.size() ) && passed;
    }
  }
  return passed;
}

static bool test_LoopFilterPelLuma()
{
  printf( "Testing LoopFilter::xPelFilterLuma\n" );

  LoopFilter ref( /*enableOpt=*/false );
  LoopFilter opt( /*enableOpt=*/true );

  const int stride = 32, rows = 20;
  bool      passed = true;
  unsigned  num_cases = g_fastUnitTest ? 10 : NUM_CASES;

  for( int bd = 8; bd <= 10; bd += 2 )
  {
    const int maxVal = ( 1 << bd ) - 1;
    const int maxTc  = 395 >> ( 10 - bd );   // the largest tc of the bit depth (LoopFilter's tc table)

    // fixed buffers: all zero, all maximum, alternating
    for( int pattern = 0; pattern < 3; pattern++ )
    {
      std::vector<Pel> buf( stride * rows );
      for( int i = 0; i < stride * rows; i++ ) buf[i] = pattern == 0 ? 0 : pattern == 1 ? maxVal : ( i & 1 ) * maxVal;
      passed = check_xPelFilterLuma( ref, opt, buf, 1, bd ) && passed;
      passed = check_xPelFilterLuma( ref, opt, buf, maxTc, bd ) && passed;
    }

    for( unsigned i = 0; i < num_cases; i++ )
    {
      // uniform random samples
      std::vector<Pel> buf( stride * rows );
      for( Pel& v : buf ) v = rand() % ( maxVal + 1 );
      passed = check_xPelFilterLuma( ref, opt, buf, 1 + rand() % maxTc, bd ) && passed;

      // samples near 0 and the maximum only, with a large tc: the weak filter clips at both ends
      for( Pel& v : buf ) v = ( rand() & 1 ) ? rand() % 8 : maxVal - rand() % 8;
      passed = check_xPelFilterLuma( ref, opt, buf, maxTc - rand() % 8, bd ) && passed;

      // lines that differ: each line (row and column alike) a ramp with its own level, slope and step at the edge,
      // up or down, sized around the weak filter's threshold, so lines pass and fail and the clamps vary per line
      const int tc = 1 + rand() % ( maxTc / 8 );
      int level[32], slope[32], jump[32];
      for( int k = 0; k < 32; k++ )
      {
        level[k] = rand() % ( maxVal + 1 );
        slope[k] = rand() % 9 - 4;
        jump[k]  = ( rand() % ( 36 * tc + 1 ) ) * ( ( rand() & 1 ) ? 1 : -1 );
      }
      for( int vertical = 0; vertical < 2; vertical++ )
      {
        for( int y = 0; y < rows; y++ )
          for( int x = 0; x < stride; x++ )
          {
            const int line = vertical ? y : x;
            const int dist = vertical ? x - 12 : y - 8;   // distance from the edge, >= 0 on the Q side
            const int v    = level[line] + slope[line] * dist + ( dist >= 0 ? jump[line] : 0 ) + rand() % 3;
            buf[y * stride + x] = Pel( v < 0 ? 0 : v > maxVal ? maxVal : v );
          }
        passed = check_xPelFilterLuma( ref, opt, buf, tc, bd ) && passed;
      }
    }
  }
  return passed;
}

#endif   // ENABLE_SIMD_DBLF

#if ENABLE_SIMD_OPT_FGA

// The row and block kernels of the film grain analysis, as FGAnalyzer::initKernels() selects them for this CPU,
// against the scalar kernels, on random rows of widths 1..70 and two large widths, with extreme values. Nothing may be
// written past the row.

// The 16x16 DCT-II of VTM's film grain analysis, a matrix multiplication with a rounding shift 8 after each stage
static void fgaSquaredDct16Reference( const Pel* src, int stride, int maxRange, double* sum )
{
  constexpr int N = 16;
  const TMatrixCoeff* tr = g_trCoreDCT2P16[ TRANSFORM_FORWARD ][ 0 ];
  int horizontal[ N ][ N ];   // [horizontal frequency][row]
  for( int u = 0; u < N; u++ )
  {
    for( int y = 0; y < N; y++ )
    {
      int acc = 0;
      for( int k = 0; k < N; k++ )
      {
        acc += tr[ u * N + k ] * src[ y * stride + k ];
      }
      horizontal[ u ][ y ] = ( acc + 128 ) >> 8;
    }
  }
  for( int u = 0; u < N; u++ )
  {
    for( int v = 0; v < N; v++ )
    {
      int acc = 0;
      for( int k = 0; k < N; k++ )
      {
        acc += horizontal[ u ][ k ] * tr[ v * N + k ];
      }
      const int64_t c = Clip3( -maxRange, maxRange, ( acc + 128 ) >> 8 );
      sum[ u * N + v ] += (double) ( c * c );
    }
  }
}

static bool test_FGAnalyzerKernels()
{
  printf( "Testing the film grain analysis kernels\n" );

  vvenc::FgaRowKernels k;
  vvenc::FGAnalyzer::initKernels( k );
  g_tCoeffOps.initTCoeffOps();   // fgaSquaredDct16 uses the transform's SIMD

  std::mt19937 rng( 7 );
  long long    bad = 0;
  std::vector<int> widths;
  for( int w = 1; w <= 70; w++ )
  {
    widths.push_back( w );
  }
  widths.push_back( 963 );
  widths.push_back( 1920 );

  for( int bd : { 8, 10 } )   // VVenC's internal bit depth is at most 10
  {
    const Pel maxVal = (Pel) ( ( 1 << bd ) - 1 );
    std::uniform_int_distribution<int> d( 0, maxVal );
    // random samples, or only 0 and maxVal, or values close to maxVal
    auto randomRow = [&]( int n, int mode )
    {
      std::vector<Pel> r( n + 64 );
      for( auto& v : r )
      {
        const int x = d( rng );
        v = (Pel) ( mode == 0 ? x : mode == 1 ? ( x & 1 ? maxVal : 0 ) : maxVal - ( x & 7 ) );
      }
      return r;
    };
    for( int w : widths )
    {
      for( int rep = 0; rep < ( g_fastUnitTest ? 3 : 12 ); rep++ )
      {
        const int mode = rep % 3;
        auto a = randomRow( w, mode ), c = randomRow( w, mode ), b = randomRow( w, mode );

        // edge detection: Sobel and non-maximum suppression
        std::vector<Pel> m1( w + 32, -1 ), d1( w + 32, -1 ), m2( w + 32, -1 ), d2( w + 32, -1 );
        vvenc::fgaSobelCore( a.data(), c.data(), b.data(), w, 0, w, maxVal, m1.data(), d1.data() );
        k.sobel( a.data(), c.data(), b.data(), w, maxVal, m2.data(), d2.data() );
        bad += m1 != m2 || d1 != d2;
        std::vector<Pel> dir( w );
        for( auto& v : dir )
        {
          v = (Pel) ( 45 * ( d( rng ) & 3 ) );
        }
        std::vector<Pel> n1( w + 32, -1 ), n2( w + 32, -1 );
        vvenc::fgaNonMaxCore( a.data(), c.data(), b.data(), dir.data(), w, 0, w, n1.data() );
        k.nonMax( a.data(), c.data(), b.data(), dir.data(), w, n2.data() );
        bad += n1 != n2;

        // morphology
        for( bool dilate : { true, false } )
        {
          std::vector<Pel> r1( w + 32, -1 ), r2( w + 32, -1 ), c1( w + 32, -1 ), c2( w + 32, -1 );
          vvenc::fgaMorphRowCore( c.data(), w, 0, w, dilate, r1.data() );
          k.morphRow( c.data(), w, dilate, r2.data() );
          vvenc::fgaMorphColCore( a.data(), c.data(), b.data(), 0, w, dilate, c1.data() );
          k.morphCol( a.data(), c.data(), b.data(), w, dilate, c2.data() );
          bad += r1 != r2 || c1 != c2;
        }

        // row maximum, double threshold, positions of a value
        bad += vvenc::fgaRowMaxCore( c.data(), w ) != k.rowMax( c.data(), w );
        std::vector<Pel> t1 = c, t2 = c;
        const Pel low = (Pel) ( d( rng ) / 2 ), high = (Pel) std::min<int>( maxVal, 3 * low );
        vvenc::fgaClassifyCore( t1.data(), w, low, high, (Pel) ( maxVal >> 1 ), maxVal );
        k.classify( t2.data(), w, low, high, (Pel) ( maxVal >> 1 ), maxVal );
        bad += t1 != t2;
        std::vector<int> p1( w + 1, -7 ), p2( w + 1, -7 );
        const int e1 = vvenc::fgaFindEqualCore( c.data(), w, c[ w / 2 ], p1.data() );
        const int e2 = k.findEqual( c.data(), w, c[ w / 2 ], p2.data() );
        bad += e1 != e2 || p1 != p2;

        // temporal residual rows
        for( bool two : { true, false } )
        {
          std::vector<Pel> e1r( w + 32, -1 ), e2r( w + 32, -1 );
          vvenc::fgaResidualRowCore( c.data(), a.data(), two ? b.data() : nullptr, w, e1r.data() );
          k.residualRow( c.data(), a.data(), two ? b.data() : nullptr, w, e2r.data() );
          bad += e1r != e2r;
        }
      }
    }

    // 16x16 block kernels, on grain-like blocks of +-3 * maxVal (the temporal residual) and on special blocks
    for( int rep = 0; rep < ( g_fastUnitTest ? 100 : 1000 ); rep++ )
    {
      const int stride = 16 + rep % 37;
      std::vector<Pel> blk( 16 * stride + 16 );
      std::uniform_int_distribution<int> g( -3 * maxVal, 3 * maxVal );
      const int mode = rep % 4;
      for( auto& v : blk )
      {
        v = (Pel) ( mode == 0 ? g( rng ) : mode == 1 ? ( g( rng ) > 0 ? 3 * maxVal : -3 * maxVal ) : mode == 2 ? g( rng ) / 64 : 0 );
      }
      if( mode == 3 && rep % 8 == 3 )
      {
        blk[ ( rep % 16 ) * stride + ( rep / 16 ) % 16 ] = 1;   // a single non-zero sample
      }
      bad += vvenc::fgaIsZeroBlockCore( blk.data(), stride ) != k.isZeroBlock( blk.data(), stride );
      // fgaSquaredDct16 (the transform's DCT-II) against the matrix multiplication of VTM's film grain analysis
      std::vector<double> dct1( 256, 0.5 ), dct2( 256, 0.5 );
      fgaSquaredDct16Reference( blk.data(), stride, ( 1 << ( bd + 4 ) ) - 1, dct1.data() );
      vvenc::fgaSquaredDct16( blk.data(), stride, ( 1 << ( bd + 4 ) ) - 1, dct2.data() );
      bad += dct1 != dct2;
    }
  }
  return compare_value( "film grain analysis kernels, mismatching cases", 0, (int) bad );
}

#endif // ENABLE_SIMD_OPT_FGA

// A 640x256 10-bit luma picture for the film grain analysis: the left half a smooth ramp (flat blocks), the right half
// a bright ramp crossed by a dark line every 48 samples, so that the edge mask leaves no flat block there. denoised is
// the picture, orig has near-Gaussian grain of the given standard deviations added to the two halves: the sum of 12
// uniform values from the generator's raw output, which is the same in every standard library (the distributions of
// <random> are not).
static void fgaBrightTestPicture( std::vector<Pel>& orig, std::vector<Pel>& denoised, double grainLeft, double grainRight )
{
  constexpr int W = 640, H = 256;
  std::mt19937 rng( 1 );
  auto gauss = []( std::mt19937& generator )
  {
    double sum = -6.0;   // 12 uniform values in [0, 1): mean 6, variance 1
    for( int i = 0; i < 12; i++ )
    {
      sum += ( generator() >> 8 ) * ( 1.0 / 16777216.0 );
    }
    return sum;
  };
  orig.resize( W * H );
  denoised.resize( W * H );
  for( int y = 0; y < H; y++ )
  {
    for( int x = 0; x < W; x++ )
    {
      const bool right = x >= W / 2;
      const int  ramp  = ( right ? 680 : 280 ) + ( x % ( W / 2 ) ) / 4;
      const bool line  = right && x % 48 >= 7 && x % 48 <= 8;
      const int  value = line ? 400 : ramp;
      denoised[ y * W + x ] = (Pel) value;
      orig    [ y * W + x ] = (Pel) Clip3( 0, 1023, (int) std::lround( value + ( right ? grainRight : grainLeft ) * gauss( rng ) ) );
    }
  }
}

// The scaling factor the analysis signals for an 8-bit luma level, 0: none.
static int fgaSignalledScale( const vvenc::FGAnalyzer& analyzer, int level )
{
  int log2ScaleFactor = 0;
  SeiFgc::CompModel model[ MAX_NUM_COMP ];
  analyzer.getSignalledParameters( 1.0, log2ScaleFactor, model );
  for( int i = 0; model[ COMP_Y ].presentFlag && i < model[ COMP_Y ].numIntensityIntervals; i++ )
  {
    const SeiFgc::CompModelIntensityValues& iv = model[ COMP_Y ].intensityValues[ i ];
    if( level >= iv.intensityIntervalLowerBound && level <= iv.intensityIntervalUpperBound )
    {
      return iv.compModelValue[ 0 ];
    }
  }
  return 0;
}

// The improved film grain analysis on a bright area without flat blocks: it signals the grain of that area (as strong
// as on the flat area when both have the same grain), and next to none when the bright area is clean (the lowest of the
// scaling function's quantization levels is not exactly zero).
static bool test_FGAnalyzerBrightLevels()
{
  printf( "Testing the film grain analysis on bright levels without flat blocks\n" );
  constexpr int W = 640, H = 256;
  const int  bitDepths [ MAX_NUM_CH ]   = { 10, 10 };
  const bool doAnalysis[ MAX_NUM_COMP ] = { true, false, false };
  const int  flatLevel = 80, brightLevel = 180;   // 8-bit levels inside the two ramps

  bool passed = true;
  for( const bool grainyBright : { true, false } )
  {
    std::vector<Pel> orig, denoised;
    fgaBrightTestPicture( orig, denoised, 8.0, grainyBright ? 8.0 : 0.0 );
    const Area area( 0, 0, W, H );
    const CPelUnitBuf origBuf( CHROMA_400, CPelBuf( orig.data(), W, area ) );
    const CPelUnitBuf denoisedBuf( CHROMA_400, CPelBuf( denoised.data(), W, area ) );

    vvenc::FGAnalyzer analyzer;
    analyzer.init( W, H, CHROMA_400, bitDepths, doAnalysis, true );
    analyzer.estimateGrainParameters( origBuf, denoisedBuf );

    const int flatScale   = fgaSignalledScale( analyzer, flatLevel );
    const int brightScale = fgaSignalledScale( analyzer, brightLevel );
    passed = compare_value( "film grain signalled on the flat area", true, flatScale > 0 ) && passed;
    if( grainyBright )
    {
      passed = compare_value( "bright area's grain within a quarter of the flat area's", true,
                              4 * brightScale >= 3 * flatScale && 4 * brightScale <= 5 * flatScale ) && passed;
    }
    else
    {
      passed = compare_value( "clean bright area's grain below an eighth of the flat area's", true, 8 * brightScale <= flatScale ) && passed;
    }
  }
  return passed;
}

#if ENABLE_SIMD_OPT_QUANT
static bool check_needRdoq( Quant* ref, Quant* opt, unsigned num_cases )
{
  std::cout << "Testing Quant::needRdoq\n";

  DimensionGenerator rng;
  InputGenerator<TCoeff> coeffGen{ 16 }; // matches the real +-2^15 transform coefficient range

  // g_quantScales values (Rom.cpp): always positive, always < 2^15.
  static const std::vector<int> quantScales{ 10280, 11651, 13107, 14564, 16384, 18396, 20560, 23302, 26214 };

  auto run_one = [&]( const std::vector<TCoeff>& coeff, int quantCoeff, int shift, int64_t offset,
                       const std::string& label ) -> bool {
    std::ostringstream sstm;
    sstm << "Quant::needRdoq " << label << " numCoeff=" << coeff.size() << " quantCoeff=" << quantCoeff
         << " shift=" << shift << " offset=" << offset;
    bool r = ref->xNeedRdoq( coeff.data(), coeff.size(), quantCoeff, offset, shift );
    bool o = opt->xNeedRdoq( coeff.data(), coeff.size(), quantCoeff, offset, shift );
    return compare_value( sstm.str(), r, o );
  };

  bool passed = true;

  // Random sweep, kept strictly inside the real call-site domain
  // (Quant::xNeedRDOQ / Quant.cpp): numCoeff a multiple of four, shift in
  // [13,29] (traced from getTransformShift() + iQBits -- 29 is reached by
  // an 8- or 10-bit 4x4 block at QP 63), quantCoeff from the real
  // g_quantScales table, offset following the real (171|256)<<(shift-9)
  // construction.
  for( unsigned n = 0; n < num_cases; n++ )
  {
    unsigned numCoeff  = rng.get( 4, 2048, 4 );
    int      quantCoeff = rng.getOneOf( quantScales );
    int      shift      = (int)rng.get( 13, 29 );
    int64_t  offset      = ( ( rand() & 1 ) ? 171LL : 256LL ) << ( shift - 9 );

    std::vector<TCoeff> coeff( numCoeff );
    std::generate( coeff.begin(), coeff.end(), coeffGen );

    passed = run_one( coeff, quantCoeff, shift, offset, "random" ) && passed;
  }

  // Directed cases, still inside the real domain, asserted (a failure here
  // is a real bug, not an out-of-domain artifact).
  //
  // Both offset factors are required, not just for coverage: 256<<(shift-9)
  // is exactly 2^shift/2, so a coefficient's sign stops mattering once the
  // raw (unabs'd) value would go negative -- an arithmetic right shift of a
  // nonzero negative number never lands on exactly 0, so a missing-abs()
  // bug always reports "true" for negative coefficients, and with the 256
  // factor that happens to match the correct answer over most of the
  // range. The 171 factor puts offset off-centre from 2^shift/2, which is
  // what actually distinguishes "took abs() first" from "used the raw
  // signed value".
  for( unsigned numCoeff : { 4u, 8u, 12u, 16u, 2048u } ) // 4u: 4-wide remainder only; 8u: exact 8-chunk; 12u: 8-chunk + 4-wide remainder; 16u: two 8-chunks; 2048u: real max
  {
    for( int quantCoeff : { 10280, 26214 } ) // table extremes
    {
      for( int shift : { 13, 21, 29 } ) // real min, mid, real max (see comment above)
      {
        for( int64_t offsetFactor : { 171LL, 256LL } ) // both real rounding constants -- see note above
        {
          const int64_t offset = offsetFactor << ( shift - 9 );

          // all-zero
          {
            std::vector<TCoeff> coeff( numCoeff, TCoeff( 0 ) );
            passed = run_one( coeff, quantCoeff, shift, offset, "all-zero" ) && passed;
          }

          // single non-zero coefficient at the first / last / 8-chunk-boundary position
          std::vector<unsigned> positions{ 0u, numCoeff - 1 };
          if( numCoeff > 8 )
            positions.push_back( 8u );
          for( unsigned pos : positions )
          {
            for( TCoeff extreme : { TCoeff( 32767 ), TCoeff( -32768 ) } )
            {
              std::vector<TCoeff> coeff( numCoeff, TCoeff( 0 ) );
              coeff[pos] = extreme;
              passed = run_one( coeff, quantCoeff, shift, offset,
                                "single-nonzero pos=" + std::to_string( pos ) + " val=" + std::to_string( extreme ) ) &&
                       passed;
            }
          }

          // every coefficient at the most negative representable value
          {
            std::vector<TCoeff> coeff( numCoeff, TCoeff( -32768 ) );
            passed = run_one( coeff, quantCoeff, shift, offset, "all-negative-min" ) && passed;
          }

          // threshold precision, both signs: the smallest |coeff| that survives quantization
          // and one below it, both filled uniformly and isolated in the last position. The
          // negative-sign variants are what actually exercise abs() (see note above).
          //
          // m itself can exceed the real +-2^15 coefficient range for some
          // (quantCoeff, shift, offsetFactor) combinations (e.g. quantCoeff=10280,
          // shift=29, offsetFactor=171 gives m=34783): such a block can never
          // actually survive quantization at real call sites, so skip the
          // threshold cases there rather than asserting on a coefficient value
          // no real transform coefficient could hold.
          {
            const int64_t m = ( ( 1LL << shift ) - offset + quantCoeff - 1 ) / quantCoeff; // ceil((2^shift-offset)/quantCoeff)
            if( m > 32768 )
              continue;
            const TCoeff  mBelowPos = TCoeff( m > 0 ? m - 1 : 0 );
            const TCoeff  mAtPos    = TCoeff( m );
            const TCoeff  mBelowNeg = TCoeff( -(int64_t)mBelowPos );
            const TCoeff  mAtNeg    = TCoeff( -(int64_t)mAtPos );

            for( bool neg : { false, true } )
            {
              const TCoeff      mBelow = neg ? mBelowNeg : mBelowPos;
              const TCoeff      mAt    = neg ? mAtNeg    : mAtPos;
              const std::string sign   = neg ? "neg" : "pos";

              std::vector<TCoeff> below( numCoeff, mBelow );
              std::vector<TCoeff> at( numCoeff, mAt );
              std::vector<TCoeff> belowLast( numCoeff, TCoeff( 0 ) );
              std::vector<TCoeff> atLast( numCoeff, TCoeff( 0 ) );
              belowLast[numCoeff - 1] = mBelow;
              atLast[numCoeff - 1]    = mAt;

              passed = run_one( below,     quantCoeff, shift, offset, "threshold m-1 uniform " + sign ) && passed;
              passed = run_one( at,        quantCoeff, shift, offset, "threshold m uniform " + sign )   && passed;
              passed = run_one( belowLast, quantCoeff, shift, offset, "threshold m-1 last " + sign )    && passed;
              passed = run_one( atLast,    quantCoeff, shift, offset, "threshold m last " + sign )      && passed;
            }
          }
        }
      }
    }
  }

  // Function-domain edge case, not a real call-site value (the real offset
  // formula never reaches 2^shift): offset built in int64_t throughout to
  // avoid 32-bit shift UB at shift>=31. Both implementations agree here
  // (all-zero survives because offset alone reaches the threshold).
  {
    const unsigned numCoeff = 16;
    const int      shift    = 29;
    const int64_t  offset   = (int64_t)1 << shift;
    std::vector<TCoeff> coeff( numCoeff, TCoeff( 0 ) );
    passed = run_one( coeff, 26214, shift, offset, "offset==2^shift all-zero" ) && passed;
  }

  return passed;
}

// Quant::dequant's !enableScalingLists path (Quant.cpp) always passes
// transformMaximum == 32767: maxLog2TrDynamicRange is a fixed 15 (Slice.h),
// so transformMaximum = (1<<15)-1 unconditionally. inputMaximum, however,
// is NOT always 32767 -- see realInputMaximumFor() below, which mirrors the
// call site's own derivation and must be used instead of a flat constant
// once rightShift can reach -10 (see kMinRealRightShift).
static constexpr TCoeff kRealTransformMaximum = 32767;

// rightShift = IQUANT_SHIFT(6) - ((isTransformSkip?0:iTransformShift) + QP_per).
// iTransformShift = 15 - bitDepth - ((log2(w)+log2(h))>>1) - (sqrtAdj?1:0)
// (Quant.h/Quant.cpp), with bitDepth in {8,10} and QP_per bounded by baseQp's
// clip to [0, 63+6*(bitDepth-8)] (Quant.cpp). Over the reachable ordinary
// (power-of-two, 4..64), ISP-degenerate (1x16/1x32/1x64 and mirrored), and
// 4:2:0 narrow-chroma (2xN/Nx2, including SBT-halved 2x2 -- see below)
// shapes this gives non-transform-skip range [-10,7] and transform-skip
// range [-6,6], so [-10,7] overall.
//
// The -10 endpoint: CU::checkAllowedSbt (UnitTools.cpp) permits a vertical
// SBT half-split at luma CU width 8, the minimum SBT-eligible size, and
// getSbtTuTiling (UnitPartitioner.cpp) applies that same split factor to
// every component's own area, not just luma's. An 8x4 (or 4x8) inter CU in
// 4:2:0 has 4x2 (or 2x4) chroma -- already in realShapes below -- and a
// single vertical- (or horizontal-) half SBT split halves that once more to
// 2x2 (a 16x4 CU with a vertical-quarter SBT split reaches the same 2x2
// chroma shape too). SBT cannot recurse into a second split of an
// already-SBT-split TU (Partitioner::canSplit only allows an SBT split at
// currTrDepth==0), so one SBT split on an already-narrow chroma dimension
// is the only way to reach 2x2. At (log2(2)+log2(2))>>1 = 1 and QP_per's
// maximum (10 at 8-bit, 12 at 10-bit), rightShift = 6 - (15-bitDepth-1) -
// QP_per bottoms out at -10.
//
// inputMaximum tracks rightShift at that endpoint too: the call site's
// input clip depth d = min(16, 25+rightShift) is 16 (inputMaximum=32767)
// for rightShift in [-9,7], but drops to 15 (inputMaximum=16383) at
// rightShift==-10 -- see realInputMaximumFor(). Overflow check for the full
// range: clip(q, -inputMaximum-1, inputMaximum) admits the asymmetric
// minimum -inputMaximum-1, so at rightShift==-10, |q*scale| <=
// 16384*102 < 2^21, and the left shift by 10 stays under 2^31-1. For
// rightShift in [-9,7] the same argument holds a fortiori with
// inputMaximum=32767 (|q*scale| <= 32768*102 < 2^22, shifted by at most 9).
// int32 lanes never overflow.
static constexpr int kMinRealRightShift = -10;
static constexpr int kMaxRealRightShift = 7;

// Mirrors Quant::dequant's !enableScalingLists inputMaximum derivation
// (Quant.cpp): targetInputBitDepth = min(maxLog2TrDynamicRange+1, 32+rightShift-scaleBits)
// = min(16, 25+rightShift), since maxLog2TrDynamicRange is fixed at 15,
// Intermediate_Int is 32-bit, and scaleBits = IQUANT_SHIFT(6)+1 = 7.
static int realInputMaximumFor( int rightShift )
{
  const int targetInputBitDepth = std::min( 16, 25 + rightShift );
  return ( 1 << ( targetInputBitDepth - 1 ) ) - 1;
}

static bool check_dequant( Quant* ref, Quant* opt, unsigned num_cases )
{
  std::cout << "Testing Quant::dequant\n";

  DimensionGenerator rng;
  InputGenerator<TCoeffSig> coeffGen{ 16 }; // matches the real +-2^15 quantized-coefficient range

  // g_invQuantScales values (Rom.cpp), both rows flattened: always positive, always < 2^15.
  static const std::vector<int> invQuantScales{ 40, 45, 51, 57, 64, 72, 80, 90, 102 };

  auto run_one = [&]( int maxX, int maxY, int scale, const std::vector<TCoeffSig>& coeff, size_t stride,
                       int rightShift, int inputMaximum, TCoeff transformMaximum, const std::string& label ) -> bool {
    const int width  = maxX + 1;
    const int height = maxY + 1;
    std::ostringstream sstm;
    sstm << "Quant::dequant " << label << " w=" << width << " h=" << height << " scale=" << scale
         << " rightShift=" << rightShift << " inputMaximum=" << inputMaximum
         << " transformMaximum=" << transformMaximum;

    std::vector<TCoeff> outRef( (size_t)width * height );
    std::vector<TCoeff> outOpt( (size_t)width * height );
    ref->xDeQuant( maxX, maxY, scale, coeff.data(), stride, outRef.data(), rightShift, inputMaximum, transformMaximum );
    opt->xDeQuant( maxX, maxY, scale, coeff.data(), stride, outOpt.data(), rightShift, inputMaximum, transformMaximum );
    return compare_values_2d( sstm.str(), outRef.data(), outOpt.data(), height, width );
  };

  // Builds a coefficient buffer sized exactly to what a (maxX,maxY,stride) call
  // addresses -- no trailing slack -- so a genuine tight-buffer over-read (the
  // kind that would trip up ASan) isn't hidden behind extra padding.
  auto makeTightBuffer = [&]( int maxX, int maxY, size_t stride, TCoeffSig fillVal, bool useGen ) -> std::vector<TCoeffSig> {
    std::vector<TCoeffSig> buf( (size_t)maxY * stride + ( maxX + 1 ) );
    for( int y = 0; y <= maxY; y++ )
      for( int x = 0; x <= maxX; x++ )
        buf[y * stride + x] = useGen ? coeffGen() : fillVal;
    return buf;
  };

  bool passed = true;

  // Random sweep across the real call-site domain: shapes reachable via
  // ordinary (power-of-two) transforms, ISP-degenerate 1xN/Nx1 blocks, and
  // 4:2:0 chroma narrow 2xN/Nx2 blocks (including the SBT-halved 2x2
  // case -- see kMinRealRightShift above); scale from the real table;
  // rightShift from the domain derived above.
  static const std::pair<int, int> realShapes[] = {
    { 4, 4 },   { 4, 8 },   { 8, 4 },   { 8, 8 },   { 8, 16 },  { 16, 8 },  { 16, 16 }, { 16, 32 },
    { 32, 16 }, { 32, 32 }, { 32, 64 }, { 64, 32 }, { 64, 64 }, { 1, 16 },  { 1, 32 },  { 1, 64 },
    { 16, 1 },  { 32, 1 },  { 64, 1 },  { 2, 4 },   { 4, 2 },   { 2, 8 },   { 8, 2 },   { 2, 16 },
    { 16, 2 },  { 2, 32 },  { 32, 2 },  { 2, 2 },
  };

  for( unsigned n = 0; n < num_cases; n++ )
  {
    const std::pair<int, int>& shape = realShapes[rng.get( 0, (unsigned)( sizeof( realShapes ) / sizeof( realShapes[0] ) ) - 1 )];
    const int    w          = shape.first;
    const int    h          = shape.second;
    const int    scale      = rng.getOneOf( invQuantScales );
    const int    rightShift = (int)rng.get( 0, kMaxRealRightShift - kMinRealRightShift ) + kMinRealRightShift;
    const size_t stride     = w;

    std::vector<TCoeffSig> coeff = makeTightBuffer( w - 1, h - 1, stride, 0, /*useGen=*/true );
    passed = run_one( w - 1, h - 1, scale, coeff, stride, rightShift, realInputMaximumFor( rightShift ),
                      kRealTransformMaximum, "random" ) &&
             passed;
  }

  // Directed cases, still inside the real domain, asserted.
  // kMinRealRightShift+1 (-9) is the boundary where inputMaximum switches
  // back from 16383 to the ordinary 32767 -- worth its own directed point.
  const int directedShifts[] = { kMinRealRightShift, kMinRealRightShift + 1, -1, 0, 1, kMaxRealRightShift };
  for( int width : { 1, 2, 4, 8, 16, 32, 64 } )
  {
    for( int height : { 1, 2, 4 } )
    {
      for( int scale : { 40, 64, 102 } ) // table extremes plus a power-of-two middle value
      {
        for( int rightShift : directedShifts )
        {
          const size_t stride        = width;
          const int    inputMaximum  = realInputMaximumFor( rightShift );

          // all-zero
          {
            std::vector<TCoeffSig> coeff = makeTightBuffer( width - 1, height - 1, stride, 0, false );
            passed = run_one( width - 1, height - 1, scale, coeff, stride, rightShift, inputMaximum,
                              kRealTransformMaximum, "all-zero" ) &&
                     passed;
          }
          // extremes: all at the max/min representable quantized coefficient
          for( TCoeffSig extreme : { TCoeffSig( 32767 ), TCoeffSig( -32768 ) } )
          {
            std::vector<TCoeffSig> coeff = makeTightBuffer( width - 1, height - 1, stride, extreme, false );
            passed = run_one( width - 1, height - 1, scale, coeff, stride, rightShift, inputMaximum,
                              kRealTransformMaximum, "all-extreme " + std::to_string( extreme ) ) &&
                     passed;
          }
          // alternating sign, filled across the whole block
          {
            std::vector<TCoeffSig> coeff( (size_t)height * stride, TCoeffSig( 0 ) );
            for( size_t i = 0; i < coeff.size(); i++ )
              coeff[i] = ( i & 1 ) ? TCoeffSig( -32768 ) : TCoeffSig( 32767 );
            passed = run_one( width - 1, height - 1, scale, coeff, stride, rightShift, inputMaximum,
                              kRealTransformMaximum, "alternating-sign" ) &&
                     passed;
          }
          // isolated non-zero at the last lane of the second 4-lane store
          // (the width>=8 dispatch branch's high-half vst1q_s32)
          if( width >= 8 )
          {
            std::vector<TCoeffSig> coeff = makeTightBuffer( width - 1, height - 1, stride, 0, false );
            coeff[7] = TCoeffSig( -32768 );
            passed = run_one( width - 1, height - 1, scale, coeff, stride, rightShift, inputMaximum,
                              kRealTransformMaximum, "isolated pos=7" ) &&
                     passed;
          }
        }
      }
    }
  }

  // Directed real-domain boundary case: an 8x4 (or 4x8) inter CU's
  // single-half-SBT-split 2x2 chroma residual TU (see kMinRealRightShift
  // above) at QP_per's maximum drives rightShift to -10, which is also the
  // only real-domain value where inputMaximum drops below 32767 -- to
  // 16383. This is the production combination the [-9,7]/32767-only
  // assumption used to miss; exercise the kernel's input-clamp branch right
  // at that real boundary, not just the synthetic inputMaximum==100 case
  // above. scale is capped at 57 here, not the table's overall max of 102:
  // QP_per's maximum only happens at baseQp's own clipped maximum (63 at
  // 8-bit, 75 at 10-bit), which limits QP_rem -- and so g_invQuantScales's
  // column index -- to 0..3, and a square 2x2 shape takes the
  // no-sqrt-adjustment row ({40,45,51,57}), whose largest entry is 57.
  {
    const int width = 2, height = 2, scale = 57, rightShift = kMinRealRightShift;
    const int inputMaximum = realInputMaximumFor( rightShift );
    CHECK( inputMaximum != 16383, "expected the real rightShift=-10 call site to clip at 16383" );
    for( TCoeffSig q : { TCoeffSig( 0 ), TCoeffSig( 1 ), TCoeffSig( -1 ), TCoeffSig( 16382 ), TCoeffSig( 16383 ),
                        TCoeffSig( 16384 ), TCoeffSig( -16384 ), TCoeffSig( -16385 ), TCoeffSig( -16386 ),
                        TCoeffSig( 32767 ), TCoeffSig( -32768 ) } )
    {
      std::vector<TCoeffSig> coeff = makeTightBuffer( width - 1, height - 1, width, q, false );
      passed = run_one( width - 1, height - 1, scale, coeff, width, rightShift, inputMaximum, kRealTransformMaximum,
                        "2x2 SBT chroma input-clip q=" + std::to_string( q ) ) &&
               passed;
    }
  }

  // Deterministic rounding tie, checked against a hand-computed expected
  // value rather than just scalar-vs-optimized equivalence (which run_one
  // alone gives): rightShift>0's rounding add-then-shift can round a tie
  // either up or down depending on the implementation, so pin one down.
  // scale=45, rightShift=1: v = (q*scale + (1<<(rightShift-1))) >> rightShift.
  // q=1: (45+1)>>1 = 23. q=-1: (-45+1)>>1 = -44>>1 = -22 (exact, no
  // further rounding ambiguity since -44 is even).
  {
    const int width = 1, height = 1, scale = 45, rightShift = 1;
    const int inputMaximum = realInputMaximumFor( rightShift );
    for( const auto& kv : std::vector<std::pair<TCoeffSig, TCoeff>>{ { 1, 23 }, { -1, -22 } } )
    {
      const TCoeffSig q        = kv.first;
      const TCoeff    expected = kv.second;
      std::vector<TCoeffSig> coeff = makeTightBuffer( width - 1, height - 1, width, q, false );
      TCoeff outRef = 0;
      ref->xDeQuant( width - 1, height - 1, scale, coeff.data(), width, &outRef, rightShift, inputMaximum,
                     kRealTransformMaximum );
      CHECK( outRef != expected, "rounding-tie q=" + std::to_string( q ) + " expected " +
                                      std::to_string( expected ) + " got " + std::to_string( outRef ) );
      passed = run_one( width - 1, height - 1, scale, coeff, width, rightShift, inputMaximum, kRealTransformMaximum,
                        "rounding-tie q=" + std::to_string( q ) ) &&
               passed;
    }
  }

  // Function-domain edge case, not a real call-site value: an inputMaximum
  // this far below 32767 never occurs at a real call site (the smallest
  // real inputMaximum is 16383, at rightShift==-10 -- see
  // realInputMaximumFor() and the directed 2x2-chroma case above), but it's
  // the cheapest way to exercise the kernel's input-clamp branch at a small,
  // easy-to-reason-about boundary. Coefficients just below/at/above the
  // clip boundary, both signs.
  {
    const int inputMaximum = 100;
    const int width = 4, height = 2, scale = 64, rightShift = 1;
    for( TCoeffSig q : { TCoeffSig( 99 ), TCoeffSig( 100 ), TCoeffSig( 101 ), TCoeffSig( -100 ), TCoeffSig( -101 ),
                        TCoeffSig( -102 ) } )
    {
      std::vector<TCoeffSig> coeff = makeTightBuffer( width - 1, height - 1, width, q, false );
      passed = run_one( width - 1, height - 1, scale, coeff, width, rightShift, inputMaximum, kRealTransformMaximum,
                        "input-clip q=" + std::to_string( q ) ) &&
               passed;
    }
  }

  // Function-domain edge case, not a real call-site value: piQCfStride
  // always equals width at real call sites (Quant::dequant's coefficient
  // buffer, from TransformUnit::getCoeffs, is always tightly packed; see
  // Buffer.h's AreaBuf stride). This exercises the row-start address
  // arithmetic (piQCoef + y*piQCfStride) with a stride wider than the row
  // it addresses, for every width-dispatch branch including width==1.
  for( int width : { 1, 2, 4, 8, 16, 32, 64 } )
  {
    const int    height = 4;
    const size_t stride = width + 3;
    std::vector<TCoeffSig> coeff = makeTightBuffer( width - 1, height - 1, stride, 0, /*useGen=*/true );
    passed = run_one( width - 1, height - 1, 64, coeff, stride, 2, realInputMaximumFor( 2 ), kRealTransformMaximum,
                      "padded-stride" ) &&
             passed;
  }

  // width==1's batch-of-4-rows loop (see dequantNeon) falls through to a
  // scalar-style per-row tail for a non-multiple-of-4 remainder. Directed
  // heights crossing that boundary: 3 (tail only, no full batch), 5/6/7
  // (one full batch plus a 1/2/3-row tail), both with a tight and a padded
  // (piQCfStride != width) input stride, to catch a lane-to-row mixup that
  // a uniform or saturating buffer (as used elsewhere above) could hide.
  // Coefficients are small, distinct per row, and alternate sign so a
  // batch that silently permuted or dropped a row would show up as a
  // mismatch instead of coincidentally matching via clipping.
  for( int height : { 3, 5, 6, 7 } )
  {
    for( size_t stride : { ( size_t )1, ( size_t )1 + 3 } )
    {
      std::vector<TCoeffSig> coeff( ( size_t )height * stride, TCoeffSig( 0 ) );
      for( int y = 0; y < height; y++ )
        coeff[( size_t )y * stride] = TCoeffSig( ( y % 2 == 0 ) ? ( 10 + y ) : -( 10 + y ) );
      passed = run_one( 0, height - 1, 64, coeff, stride, 1, realInputMaximumFor( 1 ), kRealTransformMaximum,
                        "width=1 batch-tail boundary, stride=" + std::to_string( stride ) ) &&
               passed;
    }
  }

  return passed;
}

// The BDPCM residuals: the forward residual in place in both directions and the vertical inverse, with any 16-bit
// values (wrap-around and saturation), widths 2 to 32 (2 uses the C version) and padded strides; the whole buffers are
// compared, so that writes beyond the block are found.
static bool check_resDPCM( Quant* ref, Quant* opt, unsigned num_cases )
{
  printf( "Testing Quant::xFwdResDPCM, xInvResDPCMVer\n" );
  DimensionGenerator rng;
  auto anyCoeff = []() { return TCoeffSig( ( rand() << 8 ) ^ rand() ); };

  for( unsigned i = 0; i < num_cases; i++ )
  {
    const int width  = 1 << rng.get( 1, 5 );
    const int height = rng.get( 1, 32 );
    const int stride = width + rng.get( 0, 8 );
    std::vector<TCoeffSig> coef( stride * height );
    std::generate( coef.begin(), coef.end(), anyCoeff );

    for( bool vertical : { false, true } )
    {
      std::ostringstream sstm;
      sstm << ( vertical ? " vertical " : " horizontal " ) << width << "x" << height << " stride=" << stride;
      std::vector<TCoeffSig> fwdRef( coef ), fwdOpt( coef );
      ref->xFwdResDPCM( fwdRef.data(), stride, width, height, vertical );
      opt->xFwdResDPCM( fwdOpt.data(), stride, width, height, vertical );
      if( !compare_values_1d( "xFwdResDPCM" + sstm.str(), fwdRef.data(), fwdOpt.data(), stride * height ) )
      {
        return false;
      }
    }

    std::vector<TCoeffSig> invRef( stride * height, 0x5a5a ), invOpt( stride * height, 0x5a5a );
    ref->xInvResDPCMVer( coef.data(), stride, invRef.data(), stride, width, height );
    opt->xInvResDPCMVer( coef.data(), stride, invOpt.data(), stride, width, height );
    std::ostringstream sstm;
    sstm << "xInvResDPCMVer " << width << "x" << height << " stride=" << stride;
    if( !compare_values_1d( sstm.str(), invRef.data(), invOpt.data(), stride * height ) )
    {
      return false;
    }
  }
  return true;
}

// xQuant takes a TransformUnit by value, not flat buffers, so the test
// needs the object graph it reads from: tu.block(compID) and
// tu.cs->sps->getMaxLog2TrDynamicRange() go to CoeffCodingContext's
// constructor (ContextModelling.cpp), tu.cu->lfnstIdx goes straight to
// xQuant (QuantCore/QuantCoreSIMD/quantNeon). Hence an SPS, a
// CodingStructure pointing at it, a CodingUnit carrying lfnstIdx, and a
// TransformUnit built from a 1- or 3-CompArea UnitArea. tu.idx/tu.prev
// aren't read but are copied with the rest of the by-value TU, so they're
// set explicitly since TransformUnit::initData() leaves them alone.
static bool check_quant( Quant* ref, Quant* opt, unsigned num_cases )
{
  std::cout << "Testing Quant::quant\n";

  DimensionGenerator rng;
  InputGenerator<TCoeff> coeffGen{ 16 }; // matches the real +-2^15 transform coefficient range

  // g_quantScales values (Rom.cpp): both rows (no-sqrt-adjustment and
  // sqrt-adjustment) flattened into their 9 distinct values -- always
  // positive, always < 2^15.
  static const std::vector<int> quantScales{ 10280, 11651, 13107, 14564, 16384, 18396, 20560, 23302, 26214 };

  // SPS carries fixed-size subpicture arrays sized by MAX_NUM_SUB_PICS
  // (1<<16), making sizeof(SPS) ~1.2MB -- larger than Windows' default 1MB
  // main-thread stack, so it must be heap-allocated rather than a local.
  auto sps = std::make_unique<SPS>();
  XUCache xuCache;
  std::mutex csMutex;
  CodingStructure cs{ xuCache, &csMutex };
  cs.sps = sps.get();
  CodingUnit cu{};

  auto makeTU = [&]( int w, int h, ComponentID compID, int lfnstIdx ) -> TransformUnit {
    cu.lfnstIdx = lfnstIdx;
    TransformUnit tu( compID == COMP_Y
                           ? UnitArea( CHROMA_400, CompArea( COMP_Y, CHROMA_400, Area( 0, 0, w, h ) ) )
                           : UnitArea( CHROMA_420,
                                       CompArea( COMP_Y, CHROMA_420, Area( 0, 0, 2 * w, 2 * h ) ),
                                       CompArea( COMP_Cb, CHROMA_420, Area( 0, 0, w, h ) ),
                                       CompArea( COMP_Cr, CHROMA_420, Area( 0, 0, w, h ) ) ) );
    tu.cs   = &cs;
    tu.cu   = &cu;
    tu.idx  = 0;
    tu.prev = nullptr;
    return tu;
  };

  // Mirrors QuantCore/QuantCoreSIMD's initial-scan-position derivation
  // (Quant.cpp): the highest in-domain scan position for a shape. CGs are
  // 4 coefficients, not 16, for 2x2/2x4/4x2, so this is per-shape, not a
  // fixed 15/63/etc.
  auto maxScanPosFor = [&]( int w, int h, ComponentID compID, int lfnstIdx ) -> int {
    TransformUnit    tu( makeTU( w, h, compID, lfnstIdx ) );
    CoeffCodingContext cctx( tu, compID, false );
    const int         log2CGSize = (int)cctx.log2CGSize();
    const int         iCGNum =
        lfnstIdx > 0 ? 1 : ( std::min( 32, w ) * std::min( 32, h ) ) >> log2CGSize;
    int pos = ( iCGNum << log2CGSize ) - 1;
    if( lfnstIdx > 0 && ( ( w == 4 && h == 4 ) || ( w == 8 && h == 8 ) ) )
      pos = 7;
    return pos;
  };

  auto run_one = [&]( int w, int h, ComponentID compID, int lfnstIdx, int scale, int iQBits, bool isIRAP,
                       bool signHiding, TCoeff thrVal, const std::vector<TCoeff>& coeffIn,
                       const std::string& label ) -> bool {
    TransformUnit tu( makeTU( w, h, compID, lfnstIdx ) );
    const CCoeffBuf piCoef( const_cast<TCoeff*>( coeffIn.data() ), w, h );
    const int64_t   iAdd = int64_t( isIRAP ? 171 : 85 ) << int64_t( iQBits - 9 );

    std::vector<TCoeffSig> qRefBuf( (size_t)w * h ), qOptBuf( (size_t)w * h );
    CoeffSigBuf             qRef( qRefBuf.data(), w, h );
    CoeffSigBuf             qOpt( qOptBuf.data(), w, h );

    TCoeff uiAbsSumRef = 0, uiAbsSumOpt = 0;
    int    lastScanPosRef = -1, lastScanPosOpt = -1;

    // Poisoned, not zeroed: xQuant only writes deltaU up to its own
    // lastScanPos (see the write-set note on the comparison below), so a
    // read past that would otherwise read this sentinel rather than 0.
    // Quant::quant/xSignBitHidingHDQ itself can read past lastScanPos
    // under BDPCM, unrelated to xQuant.
    std::vector<TCoeff> deltaURef( MAX_TB_SIZEY * MAX_TB_SIZEY, TCoeff( 0xCDCDCDCD ) );
    std::vector<TCoeff> deltaUOpt( MAX_TB_SIZEY * MAX_TB_SIZEY, TCoeff( 0xCDCDCDCD ) );

    ref->xQuant( tu, compID, piCoef, qRef, uiAbsSumRef, lastScanPosRef, deltaURef.data(), scale, iQBits, iAdd,
                 -32768, 32767, signHiding, thrVal );
    opt->xQuant( tu, compID, piCoef, qOpt, uiAbsSumOpt, lastScanPosOpt, deltaUOpt.data(), scale, iQBits, iAdd,
                 -32768, 32767, signHiding, thrVal );

    std::ostringstream sstm;
    sstm << "Quant::quant " << label << " w=" << w << " h=" << h << " compID=" << (int)compID
         << " lfnst=" << lfnstIdx << " scale=" << scale << " iQBits=" << iQBits << " isIRAP=" << isIRAP
         << " signHiding=" << signHiding << " thrVal=" << thrVal;

    bool ok = compare_values_2d( sstm.str(), qRefBuf.data(), qOptBuf.data(), h, w );
    ok      = compare_value( sstm.str() + " uiAbsSum", uiAbsSumRef, uiAbsSumOpt ) && ok;
    ok      = compare_value( sstm.str() + " lastScanPos", lastScanPosRef, lastScanPosOpt ) && ok;

    // deltaU is written unconditionally by the scalar path but only when
    // signHiding is set by SIMD; that's fine since its only reader,
    // xSignBitHidingHDQ, is itself only called when signHiding is set and
    // never reads past lastScanPos. Compare just that range, and only here.
    if( signHiding )
    {
      CoeffCodingContext cctx( tu, compID, signHiding );
      for( int s = 0; s <= lastScanPosRef; s++ )
      {
        uint32_t blkPos = cctx.blockPos( s );
        ok = compare_value( sstm.str() + " deltaU s=" + std::to_string( s ), deltaURef[blkPos], deltaUOpt[blkPos] ) &&
             ok;
      }
    }
    return ok;
  };

  // Shapes reachable from Quant::quant: ordinary square/rectangular
  // power-of-two transforms, ISP-degenerate 1xN/Nx1 and 2xN/Nx2 luma, and
  // narrow 4:2:0 chroma including 2x2 (SBT-halved).
  std::vector<std::tuple<int, int, ComponentID>> ordinaryShapes;
  for( int w : { 4, 8, 16, 32, 64 } )
    for( int h : { 4, 8, 16, 32, 64 } )
      ordinaryShapes.emplace_back( w, h, COMP_Y );
  static const std::vector<std::tuple<int, int, ComponentID>> ispShapes{
      { 1, 16, COMP_Y }, { 1, 32, COMP_Y }, { 1, 64, COMP_Y }, { 16, 1, COMP_Y }, { 32, 1, COMP_Y },
      { 64, 1, COMP_Y }, { 2, 16, COMP_Y }, { 2, 32, COMP_Y }, { 2, 64, COMP_Y }, { 16, 2, COMP_Y },
      { 32, 2, COMP_Y }, { 64, 2, COMP_Y },
  };
  static const std::vector<std::tuple<int, int, ComponentID>> chromaShapes{
      { 2, 2, COMP_Cb }, { 2, 4, COMP_Cb }, { 4, 2, COMP_Cb }, { 2, 8, COMP_Cb },  { 8, 2, COMP_Cb },
      { 2, 16, COMP_Cb }, { 16, 2, COMP_Cb }, { 2, 32, COMP_Cb }, { 32, 2, COMP_Cb },
  };
  std::vector<std::tuple<int, int, ComponentID>> allShapes = ordinaryShapes;
  allShapes.insert( allShapes.end(), ispShapes.begin(), ispShapes.end() );
  allShapes.insert( allShapes.end(), chromaShapes.begin(), chromaShapes.end() );

  bool passed = true;

  // Random sweep: shape, scale, iQBits, lfnstIdx, signHiding, isIRAP
  // sampled independently from their real-reachable sets.
  for( unsigned n = 0; n < num_cases; n++ )
  {
    const auto& shape     = allShapes[rng.get( 0, (unsigned)allShapes.size() - 1 )];
    const int   w         = std::get<0>( shape );
    const int   h         = std::get<1>( shape );
    const ComponentID compID = std::get<2>( shape );
    const int  scale      = rng.getOneOf( quantScales );
    const int  iQBits     = (int)rng.get( 13, 30 );
    const bool canLfnst   = std::min( w, h ) >= 4;
    const int  lfnstIdx   = canLfnst ? (int)rng.get( 0, 2 ) : 0;
    const bool signHiding = rng.get( 0, 1 ) != 0;
    const bool isIRAP     = rng.get( 0, 1 ) != 0;

    std::vector<TCoeff> coeff( (size_t)w * h );
    std::generate( coeff.begin(), coeff.end(), coeffGen );

    passed = run_one( w, h, compID, lfnstIdx, scale, iQBits, isIRAP, signHiding, TCoeff( 8 ), coeff, "random" ) &&
             passed;
  }

  // Directed cases over a representative subset of shapes, using a real
  // scale so the extremes always reach the entropy clip and vqmovn_s32
  // narrowing-saturation path.
  static const std::vector<std::tuple<int, int, ComponentID>> directedShapes{
      { 4, 4, COMP_Y },  { 8, 8, COMP_Y },   { 16, 16, COMP_Y }, { 32, 32, COMP_Y },
      { 8, 4, COMP_Y },  { 4, 8, COMP_Y },   { 1, 16, COMP_Y },  { 16, 1, COMP_Y },
      { 2, 4, COMP_Cb }, { 4, 2, COMP_Cb },  { 2, 2, COMP_Cb },  { 8, 2, COMP_Cb },
  };
  for( auto& shape : directedShapes )
  {
    const int   w         = std::get<0>( shape );
    const int   h         = std::get<1>( shape );
    const ComponentID compID = std::get<2>( shape );
    for( int iQBits : { 13, 21, 30 } )
    {
      for( bool signHiding : { false, true } )
      {
        for( bool isIRAP : { false, true } )
        {
          const int maxPos = maxScanPosFor( w, h, compID, 0 );

          // all-zero
          {
            std::vector<TCoeff> coeff( (size_t)w * h, TCoeff( 0 ) );
            passed = run_one( w, h, compID, 0, quantScales.back(), iQBits, isIRAP, signHiding, TCoeff( 8 ), coeff,
                              "all-zero" ) &&
                     passed;
          }

          // extremes, all positions, both signs; and a distinguishable
          // alternating-small pattern, since uniform/extreme buffers can
          // hide a lane/position mixup that clipping or saturation
          // coincidentally masks.
          for( TCoeff extreme : { TCoeff( 32767 ), TCoeff( -32768 ) } )
          {
            std::vector<TCoeff> coeff( (size_t)w * h, extreme );
            passed =
                run_one( w, h, compID, 0, quantScales.back(), iQBits, isIRAP, signHiding, TCoeff( 8 ), coeff,
                        "all-extreme " + std::to_string( extreme ) ) &&
                passed;
          }
          {
            std::vector<TCoeff> coeff( (size_t)w * h );
            for( size_t i = 0; i < coeff.size(); i++ )
              coeff[i] = TCoeff( ( i % 3 == 0 ) ? 0 : ( i & 1 ) ? -TCoeff( 100 + i ) : TCoeff( 100 + i ) );
            passed = run_one( w, h, compID, 0, quantScales.back(), iQBits, isIRAP, signHiding, TCoeff( 8 ), coeff,
                              "distinguishable-small" ) &&
                     passed;
          }

          // last non-zero at 0, the shape's own max, and (for shapes
          // with more than one CG) the group boundary, using this shape's
          // own group size rather than a hardcoded 15 so narrow shapes
          // like 2x4/4x2 (4-coefficient CGs) are covered too.
          std::vector<int> positions{ 0, maxPos };
          {
            TransformUnit      tuTmp( makeTU( w, h, compID, 0 ) );
            CoeffCodingContext cctxTmp( tuTmp, compID, false );
            const int          groupSize = 1 << cctxTmp.log2CGSize();
            if( groupSize - 1 < maxPos )
              positions.push_back( groupSize - 1 );
            if( groupSize <= maxPos )
              positions.push_back( groupSize );
          }
          for( int p : positions )
          {
            std::vector<TCoeff> coeff( (size_t)w * h, TCoeff( 0 ) );
            TransformUnit       tu( makeTU( w, h, compID, 0 ) );
            CoeffCodingContext   cctx( tu, compID, signHiding );
            coeff[cctx.blockPos( p )] = TCoeff( 12345 );
            passed = run_one( w, h, compID, 0, quantScales.back(), iQBits, isIRAP, signHiding, TCoeff( 8 ), coeff,
                              "last-nonzero pos=" + std::to_string( p ) ) &&
                     passed;
          }
        }
      }
    }
  }

  // CG threshold-skip: fill the top CG(s) with coefficients at/under
  // useThres (same operation order as QuantCore, narrowing to TCoeff before
  // the division) so they're skipped, then stop at the next CG; also an
  // isolated per-row check (only the skip-candidate CG's last row exceeds
  // useThres) and the useThres<=0 case (int32 truncation of thres at high
  // iQBits) on an active multi-CG shape, where the correct behaviour is
  // zero skips: the first (highest) CG holds the last real non-zero
  // coefficient, so it's never below a <=0 threshold. Covers both a small
  // (8x8) and a large (32x32, several skipped groups) shape, and both
  // signHiding states.
  for( int w : { 8, 32 } )
  {
    const int h = w, compID_i = COMP_Y;
    for( int iQBits : { 13, 21, 28 } )
    {
      for( TCoeff thrVal : { TCoeff( 8 ), TCoeff( 0 ), TCoeff( 1 ), TCoeff( 16 ) } )
      {
        for( bool signHiding : { false, true } )
        {
          const int scale        = 26214;
          const TCoeff thres      = iQBits ? TCoeff( ( int64_t( thrVal ) << ( iQBits - 1 ) ) )
                                            : TCoeff( ( int64_t( thrVal >> 1 ) << iQBits ) );
          const TCoeff useThres   = thres / ( scale << 2 );

          TransformUnit       tu( makeTU( w, h, COMP_Y, 0 ) );
          CoeffCodingContext   cctx( tu, COMP_Y, signHiding );
          const int            groupSize = 1 << cctx.log2CGSize();

          // Top two CGs at/under useThres (or, if useThres<=0, just small
          // values, to confirm zero CGs get skipped in that case), then a
          // real coefficient in the third CG from the top.
          std::vector<TCoeff> coeff( (size_t)w * h, TCoeff( 0 ) );
          const int maxPos = maxScanPosFor( w, h, COMP_Y, 0 );
          const int topCG  = maxPos >> cctx.log2CGSize();
          TCoeff fillVal   = useThres > 0 ? useThres : TCoeff( 1 );
          if( topCG >= 1 )
            for( int n = 0; n < groupSize; n++ )
              coeff[cctx.blockPos( ( topCG << cctx.log2CGSize() ) + n )] = fillVal;
          if( topCG >= 2 )
            coeff[cctx.blockPos( ( ( topCG - 1 ) << cctx.log2CGSize() ) )] = fillVal;
          if( topCG >= 2 )
            coeff[cctx.blockPos( ( ( topCG - 2 ) << cctx.log2CGSize() ) )] = TCoeff( 12345 );

          passed = run_one( w, h, ComponentID( compID_i ), 0, scale, iQBits, false, signHiding, thrVal, coeff,
                            "threshold-skip useThres=" + std::to_string( useThres ) ) &&
                   passed;

          // per-row isolated: only the last row of the top CG exceeds
          // useThres, forcing that specific row's SIMD load to be checked.
          if( topCG >= 1 && useThres > 0 )
          {
            std::vector<TCoeff> coeffRow( (size_t)w * h, TCoeff( 0 ) );
            coeffRow[cctx.blockPos( ( topCG << cctx.log2CGSize() ) + groupSize - 1 )] = TCoeff( useThres + 1 );
            passed = run_one( w, h, COMP_Y, 0, scale, iQBits, false, signHiding, thrVal, coeffRow,
                              "threshold-skip-row" ) &&
                     passed;
          }
        }
      }
    }
  }

  // LFNST: square 4x4/8x8 forced to scan pos<=7; rectangular (4x8/8x4)
  // and 16x16 get a full CG (pos<=15) with no override.
  {
    struct LfnstCase { int w, h, pos; };
    static const std::vector<LfnstCase> lfnstCases{
        { 4, 4, 7 }, { 8, 8, 7 }, { 4, 8, 14 }, { 8, 4, 14 }, { 4, 8, 15 }, { 8, 4, 15 }, { 16, 16, 15 },
    };
    for( auto& lc : lfnstCases )
    {
      for( int lfnstIdx : { 1, 2 } )
      {
        for( bool signHiding : { false, true } )
        {
          std::vector<TCoeff> coeff( (size_t)lc.w * lc.h, TCoeff( 0 ) );
          TransformUnit        tu( makeTU( lc.w, lc.h, COMP_Y, lfnstIdx ) );
          CoeffCodingContext    cctx( tu, COMP_Y, signHiding );
          coeff[cctx.blockPos( lc.pos )] = TCoeff( 777 );
          passed = run_one( lc.w, lc.h, COMP_Y, lfnstIdx, 26214, 21, false, signHiding, TCoeff( 8 ), coeff,
                            "lfnst pos=" + std::to_string( lc.pos ) ) &&
                   passed;
        }
      }
    }
  }

  return passed;
}

static bool test_Quant()
{
  Quant ref( /*other=*/nullptr, /*useScalingLists=*/false, /*enableOpt=*/false );
  Quant opt( /*other=*/nullptr, /*useScalingLists=*/false, /*enableOpt=*/true );

  unsigned num_cases = NUM_CASES;
  bool     passed    = check_needRdoq( &ref, &opt, num_cases );
  passed             = check_dequant( &ref, &opt, num_cases ) && passed;
  passed             = check_resDPCM( &ref, &opt, num_cases ) && passed;
  passed             = check_quant( &ref, &opt, num_cases ) && passed;
  passed             = check_xFindFirstPos( &ref, &opt, num_cases ) && passed;
  passed             = check_xAllZeroLevels4x4( &ref, &opt, num_cases ) && passed;
  return passed;
}
#endif // ENABLE_SIMD_OPT_QUANT

#if ENABLE_SIMD_OPT
// The CU-tree look-ahead's TPL block coder of N x N blocks: transform, quantization, distortion, bits and reconstruction.
template<int N, typename G>
static bool check_tplCodeBlock( TplCodeBlockFn opt, unsigned num_cases, const G& residualGen )
{
  const int maxVal = 1023;
  InputGenerator<Pel> pelGen( 10, /*is_signed=*/false );
  bool passed = true;

  constexpr int STRIDE = 2 * N;
  for( unsigned n = 0; n < num_cases; n++ )
  {
    Pel org[N * STRIDE], pred[N * N], reconRef[N * STRIDE], reconOpt[N * STRIDE];
    for( int i = 0; i < N * N; i++ )
    {
      pred[i] = pelGen();
      org[( i / N ) * STRIDE + i % N] = Pel( Clip3( 0, maxVal, pred[i] + residualGen() ) );
    }
    // steps from QP -12 to 63 at 10 bits, as CuTree's BlockCoder makes them
    const double step = N * std::pow( 2.0, ( rand() % 76 - 16 ) / 6.0 ) * 4 / 2;
    const TplQuant quant = { int32_t( std::lround( 65536.0 / step ) ), ( rand() & 1 ) ? 21845 : 10923, int32_t( std::lround( 16.0 * step ) ) };
    const bool withRecon = rand() & 1;

    int64_t distRef = 0, distOpt = 0;
    int bitsRef = 0, bitsOpt = 0;
    tplCodeBlockCore<N>( org, STRIDE, pred, withRecon ? reconRef : nullptr, STRIDE, quant, maxVal, distRef, bitsRef );
    opt                ( org, STRIDE, pred, withRecon ? reconOpt : nullptr, STRIDE, quant, maxVal, distOpt, bitsOpt );

    std::ostringstream ctx;
    ctx << "tplCodeBlock" << N << " " << residualGen.input_type() << " step=" << step << " case=" << n;
    passed = compare_value( ctx.str() + " dist", distRef, distOpt ) && passed;
    passed = compare_value( ctx.str() + " bits", bitsRef, bitsOpt ) && passed;
    if( withRecon )
    {
      passed = compare_values_2d( ctx.str() + " recon", reconRef, reconOpt, N, N, STRIDE ) && passed;
    }
  }
  return passed;
}

// The CU-tree look-ahead's bilinear motion compensation of an N x N analysis block.
template<int N>
static bool check_tplPredBlock( TplPredBlockFn opt, unsigned num_cases )
{
  InputGenerator<Pel> pelGen( 10, /*is_signed=*/false );
  MinMaxGenerator<Pel> extremeGen( 10, /*is_signed=*/false );
  bool passed = true;

  constexpr int STRIDE = N + 16;
  for( unsigned n = 0; n < num_cases; n++ )
  {
    Pel src[( N + 1 ) * STRIDE], dstRef[N * N], dstOpt[N * N];
    for( int i = 0; i < ( N + 1 ) * STRIDE; i++ )
    {
      src[i] = ( n & 1 ) ? extremeGen() : pelGen();
    }
    const int fx = rand() & 15, fy = rand() & 15;
    tplPredBlockCore<N>( src, STRIDE, fx, fy, dstRef );
    opt                ( src, STRIDE, fx, fy, dstOpt );

    std::ostringstream ctx;
    ctx << "tplPredBlock" << N << " fx=" << fx << " fy=" << fy << " case=" << n;
    passed = compare_values_1d( ctx.str(), dstRef, dstOpt, N * N ) && passed;
  }
  return passed;
}

static bool test_CuTree()
{
  CuTree cuTree;
#if defined( TARGET_SIMD_X86 )
  cuTree.initCuTree_X86();
#endif
#if defined( TARGET_SIMD_ARM )
  cuTree.initCuTreeARM();
#endif
  unsigned num_cases = NUM_CASES;
  bool passed = true;
  passed = check_tplCodeBlock<8> ( cuTree.m_codeBlock[TPL_BLK_8],  num_cases, InputGenerator<int>( 11 ) ) && passed;
  passed = check_tplCodeBlock<8> ( cuTree.m_codeBlock[TPL_BLK_8],  num_cases, InputGenerator<int>( 4 ) ) && passed;
  passed = check_tplCodeBlock<8> ( cuTree.m_codeBlock[TPL_BLK_8],  num_cases, MinMaxGenerator<int>( 11 ) ) && passed;
  passed = check_tplCodeBlock<16>( cuTree.m_codeBlock[TPL_BLK_16], num_cases, InputGenerator<int>( 11 ) ) && passed;
  passed = check_tplCodeBlock<16>( cuTree.m_codeBlock[TPL_BLK_16], num_cases, InputGenerator<int>( 4 ) ) && passed;
  passed = check_tplCodeBlock<16>( cuTree.m_codeBlock[TPL_BLK_16], num_cases, MinMaxGenerator<int>( 11 ) ) && passed;
  passed = check_tplPredBlock<8> ( cuTree.m_predBlock[TPL_BLK_8],  num_cases ) && passed;
  passed = check_tplPredBlock<16>( cuTree.m_predBlock[TPL_BLK_16], num_cases ) && passed;
  return passed;
}

// BvSearchOps::containsMv on block vector lists of up to 2 * IBC_NUM_CANDIDATES entries with few distinct values, so
// that most keys are found, at varying positions; also keys that equal a list entry in one component only.
static bool test_BvSearchOps()
{
  BvSearchOps ref( /*enableOpt=*/false );
  BvSearchOps opt( /*enableOpt=*/true );

  printf( "Testing BvSearchOps::containsMv\n" );
  DimensionGenerator rng;
  std::vector<Mv> list( 2 * IBC_NUM_CANDIDATES );

  for( unsigned i = 0; i < 10 * NUM_CASES; i++ )
  {
    const int range = rng.get( 1, 8 );
    for( Mv& mv : list )
    {
      mv = Mv( int( rng.get( 0, 2 * range ) ) - range, int( rng.get( 0, 2 * range ) ) - range );
    }
    const unsigned n     = rng.get( 0, unsigned( list.size() ) );
    const Mv       entry = list[rng.get( 0, unsigned( list.size() ) - 1 )];
    for( const Mv& key : { entry, Mv( entry.hor, entry.ver + 1 ), Mv( entry.hor + 1, entry.ver ) } )
    {
      std::ostringstream sstm;
      sstm << "containsMv n=" << n << " key=(" << key.hor << "," << key.ver << ")";
      if( !compare_value( sstm.str(), ref.containsMv( list.data(), n, key ), opt.containsMv( list.data(), n, key ) ) )
      {
        return false;
      }
    }
  }

  // the chroma cost of the candidates: block widths of 1 to 40 (2 to 32 in the encoder), samples of up to 15 bits
  printf( "Testing BvSearchOps::sumAbsDiffShifted\n" );
  InputGenerator<Pel> pixels10{ 10, /*is_signed=*/false };
  MinMaxGenerator<Pel> extremes{ 15, /*is_signed=*/false };
  for( unsigned i = 0; i < NUM_CASES; i++ )
  {
    const int width  = i % 2 ? 1 << rng.get( 1, 5 ) : rng.get( 1, 40 );
    const int height = rng.get( 1, 32 );
    const int stride = width + rng.get( 0, 8 );
    const int shift  = rng.get( 0, 4 );
    std::vector<Pel> org( stride * height ), cur( stride * height );
    if( i % 3 == 2 )
    {
      std::generate( org.begin(), org.end(), extremes );
      std::generate( cur.begin(), cur.end(), extremes );
    }
    else
    {
      std::generate( org.begin(), org.end(), pixels10 );
      std::generate( cur.begin(), cur.end(), pixels10 );
    }

    std::ostringstream sstm;
    sstm << "sumAbsDiffShifted " << width << "x" << height << " stride=" << stride << " shift=" << shift;
    if( !compare_value( sstm.str(), ref.sumAbsDiffShifted( org.data(), stride, cur.data(), stride, width, height, shift ),
                                    opt.sumAbsDiffShifted( org.data(), stride, cur.data(), stride, width, height, shift ) ) )
    {
      return false;
    }
  }
  return true;
}
#endif // ENABLE_SIMD_OPT

// CuTree::selectRefs: the references the CU tree analyses a picture with are the first entries of the encoder's lists,
// taken from the pictures still available (MAX_INT: no reference); GOPCfg::isCodedAsIdr: the IDR pictures.
static bool test_CuTreeRefs()
{
  struct Case
  {
    const char*          name;
    GOPEntry             gopEntry;
    int                  poc, codingNum;
    CuTree::PocCodingNum idr, irap;   // the IDR coded last before the picture, the IRAP coded last with a lower POC
    int                  lastPoc;     // the highest POC received
    bool                 flush;
    std::map<int, int>   cached;      // POC -> coding number of the cached pictures
    bool                 ready;
    int                  ref0, ref1;
  };
  const GOPEntry b( 'B', 0, 0, 0.0, 0.0, 0.0, 1, 2, { 8, 40 }, 2, { -24, 8 } );   // POC 40: L0 32, 0; L1 64, 32
  const GOPEntry p( 'P', 0, 0, 0.0, 0.0, 0.0, 1, 1, { 16, 8 }, 0, { 16, 8 } );     // POC 56: 40, 48
  const CuTree::PocCodingNum none;
  const Case cases[] = {
    // the heads of the GOP entry's lists are usable
    { "template", b, 40, 40, none, { 32, 32 }, 95, false, { { 32, 32 }, { 64, 33 } }, true, 32, 64 },
    // idr_no_radl: the IDR at 64 is coded after the picture; L1 goes on to 32, the same as L0 (uni-prediction)
    { "idr_no_radl", b, 40, 34, none, { 32, 32 }, 95, false, { { 32, 32 }, { 64, 36 } }, true, 32, MAX_INT },
    // refresh idr: a RADL picture of the IDR at 64 cannot use 32 or 0, coded before the IDR; L0 takes L1's head
    { "RADL", b, 40, 66, { 64, 64 }, { 32, 32 }, 95, false, { { 32, 32 }, { 64, 64 } }, true, 64, MAX_INT },
    // a trailing picture of the CRA at 48 cannot use the CRA's leading picture 40: the inactive entry 48 is used
    { "trailing", p, 56, 70, none, { 48, 60 }, 95, false, { { 40, 66 }, { 48, 60 } }, true, 48, MAX_INT },
    // a reference past the last picture received: wait, or at the end of the sequence missing and the scan goes on
    { "not arrived", b, 40, 40, none, { 32, 32 }, 60, false, { { 32, 32 } }, false, 0, 0 },
    { "end of sequence", b, 40, 40, none, { 32, 32 }, 60, true, { { 32, 32 } }, true, 32, MAX_INT },
  };
  bool passed = true;
  for( const Case& c : cases )
  {
    const CuTree::RefContext ctx = { c.poc, c.codingNum, c.idr, c.irap, c.lastPoc, c.flush };
    auto codingNumOf = [&c]( int poc )
    {
      auto it = c.cached.find( poc );
      return it == c.cached.end() ? -1 : it->second;
    };
    int refPoc[2] = { 0, 0 };
    const bool ready = CuTree::selectRefs( c.gopEntry, ctx, codingNumOf, refPoc );
    if( ready != c.ready || ( ready && ( refPoc[0] != c.ref0 || refPoc[1] != c.ref1 ) ) )
    {
      printf( "CuTreeRefs %s: ready %d refs %d %d, expected %d %d %d\n", c.name, ready, refPoc[0], refPoc[1], c.ready,
              c.ref0, c.ref1 );
      passed = false;
    }
  }

  // IRAP pictures in POC order: CRA without POC0IDR (the first IRAP is an IDR, then CRAs), an IDR at POC 0 followed by
  // another IDR (no IDR above POC 0 yet), CRA with POC0IDR, refresh idr
  struct IdrCase
  {
    const char* name;
    bool        cra, poc0idr;
    int         pocs[3];
    bool        idr[3];
  };
  const IdrCase idrCases[] = {
    { "CRA", true, false, { 32, 64, 96 }, { true, false, false } },
    { "CRA, IDR at POC 0", true, false, { 0, 64, 128 }, { true, true, false } },
    { "CRA, POC0IDR", true, true, { 0, 32, 64 }, { true, false, false } },
    { "IDR", false, false, { 32, 64, 96 }, { true, true, true } },
  };
  for( const IdrCase& c : idrCases )
  {
    bool idrAbove0 = false;
    for( int i = 0; i < 3; i++ )
    {
      if( GOPCfg::isCodedAsIdr( true, c.pocs[i], c.cra, c.poc0idr, idrAbove0 ) != c.idr[i] )
      {
        printf( "CuTreeRefs isCodedAsIdr %s: POC %d, expected %d\n", c.name, c.pocs[i], c.idr[i] );
        passed = false;
      }
    }
  }
  return passed;
}

// Slice::setDecodingRefreshMarking at a CRA with a pending marking: at the first CRA after an IDR that is not at POC 0
// (POC0IDR 0: IDR at 31, CRA at 63, pocCRA still 0) the IDR stays a reference for the CRA's leading pictures; at the
// next CRA (95) the previous CRA (63) stays and the IDR goes.
static bool test_RefreshMarking()
{
  Picture pics[4];
  PicList picList;
  const int pocs[4] = { 0, 31, 63, 95 };
  for( int i = 0; i < 4; i++ )
  {
    pics[i].poc = pocs[i];
    picList.push_back( &pics[i] );
  }
  Slice slice;
  slice.nalUnitType        = VVENC_NAL_UNIT_CODED_SLICE_CRA;
  slice.associatedIRAPType = VVENC_NAL_UNIT_CODED_SLICE_CRA;
  slice.lastIDR            = 31;

  struct Case { int poc, pocCRA; bool referenced[4]; };
  const Case cases[] = {
    { 63, 0,  { false, true,  true, false } },  // first CRA: keeps the IDR (31), not POC 0
    { 95, 63, { false, false, true, true } },   // second CRA: keeps the previous CRA (63)
  };
  bool passed = true;
  for( const Case& c : cases )
  {
    for( Picture& pic : pics )
    {
      pic.isReferenced = true;
    }
    slice.poc       = c.poc;
    int  pocCRA     = c.pocCRA;
    bool pending    = true;
    slice.setDecodingRefreshMarking( pocCRA, pending, picList );
    for( int i = 0; i < 4; i++ )
    {
      if( pics[i].isReferenced != c.referenced[i] )
      {
        printf( "RefreshMarking: CRA %d, POC %d referenced %d, expected %d\n", c.poc, pocs[i], pics[i].isReferenced,
                c.referenced[i] );
        passed = false;
      }
    }
    if( pocCRA != c.poc || !pending )
    {
      printf( "RefreshMarking: CRA %d: pocCRA %d pending %d, expected %d 1\n", c.poc, pocCRA, pending, c.poc );
      passed = false;
    }
  }
  return passed;
}

static bool test_CompleteTileRectSliceMap()
{
  struct RectCase
  {
    const char* name;
    std::vector<unsigned> widths, heights;
    const char* bounds;
    std::vector<unsigned> corners;
  };
  const RectCase cases[] = {
    { "vertical unions", { 2, 1, 3 }, { 1, 3 }, "0 3 1 4 2 5", { 0, 3, 1, 4, 2, 5 } },
    { "horizontal unions", { 1, 3, 2 }, { 2, 1, 3 }, "0 2 3 5 6 8", { 0, 2, 3, 5, 6, 8 } },
    { "two inferred vertical unions", { 2, 1, 3 }, { 1, 3 }, "0 3 1 5", { 0, 3, 1, 5 } },
    { "two inferred horizontal unions", { 1, 3, 2 }, { 2, 1, 3 }, "0 5 6 8", { 0, 5, 6, 8 } },
    { "multi-width multi-height unions", { 1, 2, 3, 1 }, { 2, 1, 3 }, "0 5 2 7 8 11", { 0, 5, 2, 7, 8, 11 } },
    { "irregular negative delta", { 1, 3, 2 }, { 2, 1, 3 }, "0 0 3 6 1 2 4 8", { 0, 0, 3, 6, 1, 2, 4, 8 } },
    { "whitespace-separated unions", { 2, 1, 3 }, { 1, 3 }, " \t0\t3\n1 4\r\n2 5 \t", { 0, 3, 1, 4, 2, 5 } },
    { "one full rectangle", { 2, 1, 3 }, { 1, 3 }, "0 5", { 0, 5 } },
    { "one tile rectangle", { 3 }, { 4 }, "0 0", { 0, 0 } },
  };
  bool passed = true;
  for( const RectCase& c : cases )
  {
    const unsigned cols = static_cast<unsigned>( c.widths.size() );
    const unsigned rows = static_cast<unsigned>( c.heights.size() );
    const unsigned numTiles = cols * rows;
    const unsigned width = std::accumulate( c.widths.begin(), c.widths.end(), 0u );
    const unsigned height = std::accumulate( c.heights.begin(), c.heights.end(), 0u );
    PPS pps;
    pps.log2CtuSize = 6;
    pps.picWidthInCtu = width;
    pps.picHeightInCtu = height;
    pps.picWidthInLumaSamples = width * 64 - 16;
    pps.picHeightInLumaSamples = height * 64 - 16;
    pps.numExpTileCols = cols;
    pps.numExpTileRows = rows;
    pps.tileColWidth.assign( c.widths.begin(), c.widths.end() );
    pps.tileRowHeight.assign( c.heights.begin(), c.heights.end() );
    pps.initTiles();

    // Build the oracle from the input geometry, not the PPS boundaries or ownership maps.
    std::vector<unsigned> xBd( cols + 1, 0 ), yBd( rows + 1, 0 );
    std::partial_sum( c.widths.begin(), c.widths.end(), xBd.begin() + 1 );
    std::partial_sum( c.heights.begin(), c.heights.end(), yBd.begin() + 1 );
    std::vector<unsigned> tileOwners( width * height );
    std::vector<std::vector<int>> tileAddresses( numTiles );
    for( unsigned ty = 0; ty < rows; ++ty )
    {
      for( unsigned tx = 0; tx < cols; ++tx )
      {
        const unsigned tile = ty * cols + tx;
        for( unsigned y = yBd[ty]; y < yBd[ty + 1]; ++y )
        {
          for( unsigned x = xBd[tx]; x < xBd[tx + 1]; ++x )
          {
            const unsigned addr = y * width + x;
            tileOwners[addr] = tile;
            tileAddresses[tile].push_back( static_cast<int>( addr ) );
            passed = compare_value( std::string( c.name ) + " tile ownership", tile, pps.getTileIdx( addr ) ) && passed;
          }
        }
      }
    }

    const std::string fullBounds = "0 " + std::to_string( numTiles - 1 );
    // Reuse one PPS through explicit/default/N=1 layouts to expose stale maps and delta flags.
    for( unsigned phase = 0; phase < 8; ++phase )
    {
      const bool original = phase == 0 || phase == 1 || phase == 5 || phase == 7;
      const bool full = phase == 3 || phase == 4;
      const char* bounds = original ? c.bounds : phase == 3 ? fullBounds.c_str() : phase == 6 ? "" : nullptr;
      std::vector<unsigned> corners;
      if( original )
      {
        corners = c.corners;
      }
      else if( full )
      {
        corners = { 0, numTiles - 1 };
      }
      else
      {
        for( unsigned tile = 0; tile < numTiles; ++tile )
        {
          corners.push_back( tile );
          corners.push_back( tile );
        }
      }
      const unsigned count = static_cast<unsigned>( corners.size() / 2 );
      pps.numSlicesInPic = count;
      std::ostringstream context;
      context << "MultiSliceMap rectangles " << c.name << " phase=" << phase;
      try
      {
        std::string zeroHeights;
        for( unsigned idx = 0; idx < count; ++idx ) zeroHeights += "0 ";
        // Explicit zero heights must retain the old whole-tile rectangle maps; empty text is the default.
        const char* heights = original && ( phase == 1 || phase == 7 ) ? zeroHeights.c_str() : phase == 5 ? "" : nullptr;
        pps.initRectSliceMap( nullptr, bounds, heights );
      }
      catch( const Exception& e )
      {
        std::cerr << "failed: " << context.str() << ": " << e.what() << "\n";
        passed = false;
        continue;
      }
      passed = compare_value( context.str() + " explicit slice count", count, pps.numSlicesInPic ) && passed;
      passed = compare_value( context.str() + " tile delta signalling", bounds && bounds[0] && count > 2,
                              pps.tileIdxDeltaPresent ) && passed;
      passed = compare_value( context.str() + " map count", count, static_cast<unsigned>( pps.sliceMap.size() ) ) && passed;
      passed = compare_value( context.str() + " rectangle count", count, static_cast<unsigned>( pps.rectSlices.size() ) ) && passed;
      passed = compare_value( context.str() + " ownership size", width * height,
                              static_cast<unsigned>( pps.ctuToSliceIdx.size() ) ) && passed;
      if( pps.sliceMap.size() != count || pps.rectSlices.size() != count || pps.ctuToSliceIdx.size() != width * height )
      {
        return false;
      }
      std::vector<unsigned> owners( width * height, count ), visits( width * height, 0 );
      for( unsigned idx = 0; idx < count; ++idx )
      {
        const unsigned first = corners[2 * idx], last = corners[2 * idx + 1];
        const unsigned left = first % cols, top = first / cols, right = last % cols, bottom = last / cols;
        const std::string sliceContext = context.str() + " slice=" + std::to_string( idx );
        const RectSlice& rect = pps.rectSlices[idx];
        const SliceMap& map = pps.sliceMap[idx];
        passed = compare_value( sliceContext + " first tile", first, rect.tileIdx ) && passed;
        passed = compare_value( sliceContext + " width in tiles", right - left + 1, rect.sliceWidthInTiles ) && passed;
        passed = compare_value( sliceContext + " height in tiles", bottom - top + 1, rect.sliceHeightInTiles ) && passed;
        passed = compare_value( sliceContext + " slices in tile", 1u, rect.numSlicesInTile ) && passed;
        passed = compare_value( sliceContext + " height in CTUs", yBd[bottom + 1] - yBd[top], rect.sliceHeightInCtu ) && passed;
        passed = compare_value( sliceContext + " slice ID", idx, map.sliceID ) && passed;
        if( idx > 0 )
        {
          const int expectedDelta = static_cast<int>( first ) - static_cast<int>( corners[2 * ( idx - 1 )] );
          const int actualDelta = static_cast<int>( rect.tileIdx ) - static_cast<int>( pps.rectSlices[idx - 1].tileIdx );
          passed = compare_value( sliceContext + " signed tile delta", expectedDelta, actualDelta ) && passed;
        }
        std::vector<int> expected;
        for( unsigned ty = top; ty <= bottom; ++ty )
        {
          for( unsigned tx = left; tx <= right; ++tx )
          {
            const std::vector<int>& addresses = tileAddresses[ty * cols + tx];
            expected.insert( expected.end(), addresses.begin(), addresses.end() );
            for( const int addr : addresses )
            {
              owners[addr] = idx;
            }
          }
        }
        const unsigned size = static_cast<unsigned>( expected.size() );
        passed = compare_value( sliceContext + " CTU count", size, map.numCtuInSlice ) && passed;
        passed = compare_value( sliceContext + " address count", size, static_cast<unsigned>( map.ctuAddrInSlice.size() ) ) && passed;
        if( map.ctuAddrInSlice.size() == size )
        {
          passed = compare_values_1d( sliceContext + " tile row/column then tile-local raster traversal",
                                      expected.data(), map.ctuAddrInSlice.data(), size ) && passed;
        }
        for( const int addr : map.ctuAddrInSlice )
        {
          const bool inside = addr >= 0 && static_cast<unsigned>( addr ) < width * height;
          passed = compare_value( sliceContext + " CTU in picture", true, inside ) && passed;
          if( inside )
          {
            ++visits[addr];
            passed = compare_value( sliceContext + " mapped owner", idx, pps.ctuToSliceIdx[addr] ) && passed;
          }
        }
      }
      for( unsigned addr = 0; addr < width * height; ++addr )
      {
        passed = compare_value( context.str() + " full coverage exactly once", 1u, visits[addr] ) && passed;
        passed = compare_value( context.str() + " independent raster ownership", owners[addr], pps.ctuToSliceIdx[addr] ) && passed;
      }
      for( const bool acrossSlices : { false, true } )
      {
        pps.loopFilterAcrossSlicesEnabled = acrossSlices;
        for( const bool acrossTiles : { false, true } )
        {
          pps.loopFilterAcrossTilesEnabled = acrossTiles;
          for( int y = 0; y < static_cast<int>( height ); ++y )
          {
            for( int x = 0; x < static_cast<int>( width ); ++x )
            {
              for( int dy = -1; dy <= 1; ++dy )
              {
                for( int dx = -1; dx <= 1; ++dx )
                {
                  const int nx = x + dx, ny = y + dy;
                  const bool inside = nx >= 0 && ny >= 0 && nx < static_cast<int>( width ) && ny < static_cast<int>( height );
                  const bool sameTile = inside && tileOwners[y * width + x] == tileOwners[ny * width + nx];
                  const bool sameSlice = inside && owners[y * width + x] == owners[ny * width + nx];
                  const bool expected = inside && ( acrossTiles || sameTile ) && ( acrossSlices || sameSlice );
                  std::ostringstream filterContext;
                  filterContext << context.str() << " filter (" << x << "," << y << ") offset=(" << dx << "," << dy
                                << ") acrossTiles=" << acrossTiles << " acrossSlices=" << acrossSlices;
                  passed = compare_value( filterContext.str(), expected, pps.canFilterCtuBdry( x, y, dx, dy ) ) && passed;
                }
              }
            }
          }
        }
      }
    }
  }

  struct InvalidCase
  {
    const char* name;
    unsigned count;
    const char* bounds;
    const char* diagnostic;
  };
  const InvalidCase invalidCases[] = {
    { "zero count", 0, "0 5", "at least one" },
    { "excess count", MAX_SLICES + 1u, "0 5", "exceeds valid range" },
    { "count smaller than pairs", 2, "0 3 1 5 2 5", "extra values" },
    { "count larger than pairs", 4, "0 3 1 4 2 5", "one top-left/bottom-right" },
    { "default tile count mismatch", 3, nullptr, "one slice per tile" },
    { "empty default tile count mismatch", 3, "", "one slice per tile" },
    { "whitespace only", 3, " \t\r\n", "one top-left/bottom-right" },
    { "missing pair", 3, "0 3 1 4", "one top-left/bottom-right" },
    { "odd token count", 3, "0 3 1 4 2", "one top-left/bottom-right" },
    { "malformed token", 3, "0 3 1 x 2 5", "one top-left/bottom-right" },
    { "decimal token", 3, "0 3 1.0 4 2 5", "one top-left/bottom-right" },
    { "comma separators", 3, "0,3 1,4 2,5", "one top-left/bottom-right" },
    { "extra pair", 3, "0 3 1 4 2 5 0 0", "extra values" },
    { "trailing junk", 3, "0 3 1 4 2 5x", "extra values" },
    { "integer parse overflow", 3, "0 3 1 4 2 9223372036854775808", "one top-left/bottom-right" },
    { "negative tile", 3, "0 3 -1 4 2 5", "out of range" },
    { "first tile out of range", 3, "0 3 6 4 2 5", "out of range" },
    { "last tile out of range", 3, "0 3 1 6 2 5", "out of range" },
    { "reversed columns", 3, "0 0 2 3 1 5", "reversed rectangle corners" },
    { "reversed rows", 3, "0 0 3 1 2 5", "reversed rectangle corners" },
    { "overlap", 3, "0 3 1 4 1 5", "overlap" },
    { "gap", 3, "0 0 1 4 2 5", "does not cover every tile" },
    { "first restriction with full coverage", 3, "1 4 0 3 2 5", "must start at tile 0" },
    { "final restriction with full coverage", 4, "0 0 1 1 3 5 2 2", "must end at the bottom-right tile" },
    { "two-slice inference", 2, "0 0 2 5", "cannot be inferred for two slices" },
    { "one partial rectangle", 1, "0 3", "must end at the bottom-right tile" },
  };
  for( const InvalidCase& c : invalidCases )
  {
    PPS pps;
    pps.log2CtuSize = 6;
    pps.picWidthInCtu = pps.picHeightInCtu = 5;
    pps.picWidthInLumaSamples = pps.picHeightInLumaSamples = 320;
    pps.numExpTileCols = 3;
    pps.numExpTileRows = 2;
    pps.tileColWidth = { 1, 3, 1 };
    pps.tileRowHeight = { 2, 3 };
    pps.numSlicesInPic = c.count;
    pps.initTiles();
    const std::string context = std::string( "MultiSliceMap invalid rectangle " ) + c.name;
    bool rejected = false;
    try
    {
      pps.initRectSliceMap( nullptr, c.bounds );
    }
    catch( const Exception& e )
    {
      rejected = true;
      passed = compare_value( context + " diagnostic", true,
                              std::string( e.what() ).find( c.diagnostic ) != std::string::npos ) && passed;
    }
    passed = compare_value( context + " rejected", true, rejected ) && passed;
  }
  return passed;
}

static bool test_RectSliceCtuHeightMap()
{
  struct HeightCase
  {
    const char* name;
    std::vector<unsigned> widths, tileHeights, corners, heights;
  };
  const HeightCase cases[] = {
    { "first tile unequal bands", { 1, 3, 2 }, { 4, 5 }, { 0, 0, 0, 0, 1, 2, 3, 5 }, { 1, 3, 0, 0 } },
    { "nonfirst tile repeated bands", { 1, 3, 2 }, { 4, 5 }, { 0, 0, 1, 1, 1, 1, 1, 1, 2, 2, 3, 5 }, { 0, 1, 2, 1, 0, 0 } },
    { "bottom-right unequal repeated bands", { 1, 3, 2 }, { 4, 5 }, { 0, 2, 3, 4, 5, 5, 5, 5, 5, 5 }, { 0, 0, 2, 1, 2 } },
    { "mixed groups and whole rectangles", { 1, 3, 2 }, { 4, 5 },
      { 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 2, 2, 3, 4, 5, 5, 5, 5, 5, 5 }, { 1, 3, 1, 2, 1, 0, 0, 2, 1, 2 } },
    { "two slices split entire tile", { 3 }, { 5 }, { 0, 0, 0, 0 }, { 2, 3 } },
    { "single positive full-height band", { 3 }, { 5 }, { 0, 0 }, { 5 } },
    { "nonfirst single positive full-height band", { 1, 3, 2 }, { 4, 5 }, { 0, 0, 1, 1, 2, 2, 3, 5 }, { 0, 4, 0, 0 } },
    { "all whole-tile zeros", { 1, 3, 2 }, { 4, 5 }, { 0, 3, 1, 4, 2, 5 }, { 0, 0, 0 } },
  };
  bool passed = true;
  const auto sps = std::make_unique<SPS>();
  const auto slice = std::make_unique<Slice>();
  for( const HeightCase& c : cases )
  {
    const unsigned cols = static_cast<unsigned>( c.widths.size() );
    const unsigned rows = static_cast<unsigned>( c.tileHeights.size() );
    const unsigned width = std::accumulate( c.widths.begin(), c.widths.end(), 0u );
    const unsigned height = std::accumulate( c.tileHeights.begin(), c.tileHeights.end(), 0u );
    const unsigned count = static_cast<unsigned>( c.heights.size() );
    std::vector<unsigned> xBd( cols + 1, 0 ), yBd( rows + 1, 0 );
    std::partial_sum( c.widths.begin(), c.widths.end(), xBd.begin() + 1 );
    std::partial_sum( c.tileHeights.begin(), c.tileHeights.end(), yBd.begin() + 1 );
    std::string bounds, heights;
    for( unsigned corner : c.corners ) bounds += std::to_string( corner ) + " ";
    for( unsigned band : c.heights ) heights += std::to_string( band ) + " ";
    PPS pps;
    pps.log2CtuSize = 6;
    pps.picWidthInCtu = width;
    pps.picHeightInCtu = height;
    pps.picWidthInLumaSamples = width * 64 - 8;
    pps.picHeightInLumaSamples = height * 64 - 16;
    pps.numExpTileCols = cols;
    pps.numExpTileRows = rows;
    pps.tileColWidth = c.widths;
    pps.tileRowHeight = c.tileHeights;
    pps.initTiles();
    // Reuse the same PPS across explicit bands, default tiles, then bands again.
    for( unsigned phase = 0; phase < 4; ++phase )
    {
      if( phase == 2 )
      {
        pps.numSlicesInPic = cols * rows;
        pps.initRectSliceMap( nullptr );
        continue;
      }
      const std::string context = std::string( "MultiSliceMap CTU heights " ) + c.name + " phase=" + std::to_string( phase );
      pps.numSlicesInPic = count;
      try
      {
        pps.initRectSliceMap( nullptr, bounds.c_str(), heights.c_str() );
      }
      catch( const Exception& e )
      {
        std::cerr << "failed: " << context << ": " << e.what() << "\n";
        passed = false;
        continue;
      }
      passed = compare_value( context + " explicit count", count, pps.numSlicesInPic ) && passed;
      passed = compare_value( context + " tile delta signalling", count > 2, pps.tileIdxDeltaPresent ) && passed;
      if( pps.sliceMap.size() != count || pps.rectSlices.size() != count || pps.ctuToSliceIdx.size() != width * height )
      {
        std::cerr << "failed: " << context << " map dimensions\n";
        return false;
      }
      std::vector<unsigned> usedRows( cols * rows, 0 ), owners( width * height, count ), visits( width * height, 0 );
      std::vector<unsigned> tileOwners( width * height, cols * rows );
      for( unsigned idx = 0; idx < count; ++idx )
      {
        const unsigned first = c.corners[2 * idx], last = c.corners[2 * idx + 1];
        const unsigned left = first % cols, top = first / cols, right = last % cols, bottom = last / cols;
        const bool band = c.heights[idx] > 0;
        const unsigned bandStart = usedRows[first];
        unsigned groupSize = 1;
        if( band )
        {
          if( idx > 0 && c.heights[idx - 1] > 0 && c.corners[2 * ( idx - 1 )] == first ) groupSize = 0;
          else
            while( idx + groupSize < count && c.heights[idx + groupSize] > 0
                   && c.corners[2 * ( idx + groupSize )] == first ) ++groupSize;
        }
        const std::string sliceContext = context + " slice=" + std::to_string( idx );
        const RectSlice& rect = pps.rectSlices[idx];
        const SliceMap& map = pps.sliceMap[idx];
        passed = compare_value( sliceContext + " first tile", first, rect.tileIdx ) && passed;
        passed = compare_value( sliceContext + " tile width", right - left + 1, rect.sliceWidthInTiles ) && passed;
        passed = compare_value( sliceContext + " tile height", bottom - top + 1, rect.sliceHeightInTiles ) && passed;
        passed = compare_value( sliceContext + " first group count / following zero", groupSize, rect.numSlicesInTile ) && passed;
        passed = compare_value( sliceContext + " CTU height", band ? c.heights[idx] : yBd[bottom + 1] - yBd[top], rect.sliceHeightInCtu ) && passed;
        passed = compare_value( sliceContext + " slice ID", idx, map.sliceID ) && passed;
        std::vector<int> expected;
        unsigned expectedTiles = 0, expectedTileRows = 0;
        for( unsigned ty = top; ty <= bottom; ++ty )
        for( unsigned tx = left; tx <= right; ++tx )
        {
          const unsigned tile = ty * cols + tx;
          const unsigned start = yBd[ty] + ( band ? bandStart : 0 );
          const unsigned end = band ? start + c.heights[idx] : yBd[ty + 1];
          ++expectedTiles;
          expectedTileRows += end - start;
          for( unsigned y = start; y < end; ++y )
          for( unsigned x = xBd[tx]; x < xBd[tx + 1]; ++x )
          {
            const unsigned addr = y * width + x;
            expected.push_back( static_cast<int>( addr ) );
            owners[addr] = idx;
            tileOwners[addr] = tile;
          }
        }
        if( band ) usedRows[first] += c.heights[idx];
        const unsigned size = static_cast<unsigned>( expected.size() );
        passed = compare_value( sliceContext + " CTU count", size, map.numCtuInSlice ) && passed;
        passed = compare_value( sliceContext + " address count", size, static_cast<unsigned>( map.ctuAddrInSlice.size() ) ) && passed;
        if( map.ctuAddrInSlice.size() == size )
          passed = compare_values_1d( sliceContext + " independent tile/band raster oracle", expected.data(), map.ctuAddrInSlice.data(), size ) && passed;
        for( int addr : map.ctuAddrInSlice )
        {
          if( addr < 0 || static_cast<unsigned>( addr ) >= width * height ) return false;
          ++visits[addr];
        }
        slice->sliceMap = map;
        for( bool entryPoints : { false, true } )
        for( bool wpp : { false, true } )
        {
          sps->entryPointsPresent = entryPoints;
          sps->entropyCodingSyncEnabled = wpp;
          const int entries = entryPoints ? static_cast<int>( wpp ? expectedTileRows : expectedTiles ) - 1 : 0;
          passed = compare_value( sliceContext + " entry points present=" + std::to_string( entryPoints ) + " WPP=" + std::to_string( wpp ),
                                  entries, slice->getNumEntryPoints( *sps, pps ) ) && passed;
        }
      }
      for( unsigned addr = 0; addr < width * height; ++addr )
      {
        passed = compare_value( context + " no holes/overlaps", 1u, visits[addr] ) && passed;
        passed = compare_value( context + " independent CTU owner", owners[addr], pps.ctuToSliceIdx[addr] ) && passed;
        passed = compare_value( context + " independent tile owner", tileOwners[addr], pps.getTileIdx( addr ) ) && passed;
      }
      for( bool acrossSlices : { false, true } )
      for( bool acrossTiles : { false, true } )
      {
        pps.loopFilterAcrossSlicesEnabled = acrossSlices;
        pps.loopFilterAcrossTilesEnabled = acrossTiles;
        for( int y = 0; y < static_cast<int>( height ); ++y )
        for( int x = 0; x < static_cast<int>( width ); ++x )
        for( int dy = -1; dy <= 1; ++dy )
        for( int dx = -1; dx <= 1; ++dx )
        {
          const int nx = x + dx, ny = y + dy;
          const bool inside = nx >= 0 && ny >= 0 && nx < static_cast<int>( width ) && ny < static_cast<int>( height );
          const bool allowed = inside && ( acrossSlices || owners[y * width + x] == owners[ny * width + nx] )
                                      && ( acrossTiles || tileOwners[y * width + x] == tileOwners[ny * width + nx] );
          passed = compare_value( context + " band/tile filter boundary", allowed, pps.canFilterCtuBdry( x, y, dx, dy ) ) && passed;
        }
      }
    }
  }
  struct InvalidCase { const char* name; unsigned count; const char* bounds; const char* heights; };
  const InvalidCase invalidCases[] = {
    { "zero count with heights", 0, "0 5", "0" },
    { "excess count with heights", MAX_SLICES + 1u, "0 5", "0" },
    { "missing bounds", 4, nullptr, "1 3 0 0" },
    { "empty bounds with zeros", 6, "", "0 0 0 0 0 0" },
    { "whitespace heights", 4, "0 0 0 0 1 2 3 5", " \t\n" },
    { "too few heights", 4, "0 0 0 0 1 2 3 5", "1 3 0" },
    { "too many heights", 4, "0 0 0 0 1 2 3 5", "1 3 0 0 0" },
    { "negative height", 4, "0 0 0 0 1 2 3 5", "-1 5 0 0" },
    { "garbage height", 4, "0 0 0 0 1 2 3 5", "1 garbage 0 0" },
    { "decimal height", 4, "0 0 0 0 1 2 3 5", "1 3.0 0 0" },
    { "comma heights", 4, "0 0 0 0 1 2 3 5", "1,3,0,0" },
    { "trailing garbage", 4, "0 0 0 0 1 2 3 5", "1 3 0 0x" },
    { "integer overflow", 4, "0 0 0 0 1 2 3 5", "1 9223372036854775808 0 0" },
    { "unsigned height overflow", 4, "0 0 0 0 1 2 3 5", "1 4294967296 0 0" },
    { "underfilled group", 4, "0 0 0 0 1 2 3 5", "1 2 0 0" },
    { "overfilled group", 4, "0 0 0 0 1 2 3 5", "2 3 0 0" },
    { "nonconsecutive group", 4, "0 0 1 2 0 0 3 5", "1 0 3 0" },
    { "positive multi-tile rectangle", 2, "0 2 3 5", "4 0" },
    { "old duplicate zero bounds", 4, "0 0 0 0 1 2 3 5", "0 0 0 0" },
    { "duplicate bounds with empty heights", 4, "0 0 0 0 1 2 3 5", "" },
    { "duplicate bounds with null heights", 4, "0 0 0 0 1 2 3 5", nullptr },
    { "whole tile then band overlap", 4, "0 0 0 0 1 2 3 5", "0 4 0 0" },
    { "band then whole tile overlap", 4, "0 0 0 0 1 2 3 5", "4 0 0 0" },
    { "bottom-right underfilled", 4, "0 2 3 4 5 5 5 5", "0 0 1 3" },
  };
  for( const InvalidCase& c : invalidCases )
  {
    PPS pps;
    pps.log2CtuSize = 6;
    pps.picWidthInCtu = 6;
    pps.picHeightInCtu = 9;
    pps.picWidthInLumaSamples = 384;
    pps.picHeightInLumaSamples = 560;
    pps.numExpTileCols = 3;
    pps.numExpTileRows = 2;
    pps.tileColWidth = { 1, 3, 2 };
    pps.tileRowHeight = { 4, 5 };
    pps.numSlicesInPic = c.count;
    pps.initTiles();
    bool rejected = false;
    try { pps.initRectSliceMap( nullptr, c.bounds, c.heights ); }
    catch( const Exception& ) { rejected = true; }
    passed = compare_value( std::string( "MultiSliceMap invalid CTU heights " ) + c.name, true, rejected ) && passed;
  }
  return passed;
}

static bool test_MultiSliceRefCtuLineReady()
{
  bool passed = true;
  const unsigned height = 6;
  const int checkRow = 3;
  const int activeRefs = 2;
  struct Geometry { unsigned cols, rows; };
  for( const Geometry geometry : { Geometry{ 1, 1 }, Geometry{ 3, 1 }, Geometry{ 1, 3 }, Geometry{ 3, 3 } } )
  {
    const unsigned cols = geometry.cols, rows = geometry.rows;
    for( const unsigned count : { 1u, rows == 1 ? 3u : cols * rows } )
    {
      const auto spsStorage = std::make_unique<SPS>();
      SPS& sps = *spsStorage;
      sps.CTUSize = 64;
      sps.log2MinCodingBlockSize = MIN_CU_LOG2;
      const auto ppsStorage = std::make_unique<PPS>();
      PPS& pps = *ppsStorage;
      pps.log2CtuSize = 6;
      pps.picWidthInCtu = 2 * cols;
      pps.picHeightInCtu = height;
      pps.picWidthInLumaSamples = pps.picWidthInCtu * 64;
      pps.picHeightInLumaSamples = height * 64;
      pps.numExpTileCols = cols;
      pps.numExpTileRows = rows;
      pps.tileColWidth.assign( cols, 2 );
      pps.tileRowHeight.assign( rows, height / rows );
      pps.numSlicesInPic = count;
      pps.loopFilterAcrossSlicesEnabled = false;
      pps.loopFilterAcrossTilesEnabled = false;
      pps.initTiles();
      pps.initRectSliceMap( nullptr );
      const unsigned maxQtSize[3] = { 64, 64, 64 };
      const PreCalcValues pcv( sps, pps, maxQtSize );
      const int ready = static_cast<int>( cols ) + 1;
      const bool prefixRequired = count > 1 || rows > 1;
      const std::string context = "MultiSliceMap refPicCtuLineReady cols=" + std::to_string( cols )
                                + " tileRows=" + std::to_string( rows ) + " slices=" + std::to_string( count );

      Picture refs[NUM_REF_PIC_LIST_01][activeRefs];
      const auto sliceStorage = std::make_unique<Slice>();
      Slice& slice = *sliceStorage;
      slice.sps = &sps;
      slice.pps = &pps;
      slice.sliceType = VVENC_B_SLICE;
      for( int list = 0; list < NUM_REF_PIC_LIST_01; ++list )
      {
        slice.numRefIdx[list] = activeRefs;
        for( int index = 0; index < activeRefs; ++index )
        {
          // Match finalInit's heap-owned row counters without allocating unused picture buffers or a CS.
          refs[list][index].m_tileColsDone = new std::vector<std::atomic<int>>( pcv.heightInCtus );
          slice.refPicList[list][index] = &refs[list][index];
        }
      }
      auto setReadyRows = [&]( int lastRow )
      {
        for( auto& list : refs )
        {
          for( Picture& ref : list )
          {
            for( unsigned row = 0; row < height; ++row )
            {
              ref.m_tileColsDone->at( row ) = static_cast<int>( row ) <= lastRow ? ready : 0;
            }
          }
        }
      };
      auto expectReady = [&]( const std::string& name, int row, bool expected )
      {
        passed = compare_value( context + " " + name, expected, refPicCtuLineReady( slice, row, pcv ) ) && passed;
      };

      setReadyRows( checkRow );
      expectReady( "all prefix published, later rows incomplete", checkRow, true );
      expectReady( "first row only", 0, true );
      for( int list = 0; list < NUM_REF_PIC_LIST_01; ++list )
      {
        for( int index = 0; index < activeRefs; ++index )
        {
          auto& done = *refs[list][index].m_tileColsDone;
          const std::string refContext = "L" + std::to_string( list ) + " ref=" + std::to_string( index );
          for( int row = 0; row <= checkRow; ++row )
          {
            // numTileCols is fully reconstructed but lacks the additional border-publication increment.
            for( const int incomplete : { 0, static_cast<int>( cols ) } )
            {
              done.at( row ) = incomplete;
              const bool expected = !prefixRequired && row != checkRow;
              expectReady( refContext + " incomplete row=" + std::to_string( row )
                           + " tileColsDone=" + std::to_string( incomplete ), checkRow, expected );
              done.at( row ) = ready;
            }
          }
          expectReady( refContext + " prefix publication restored", checkRow, true );

          // Populated but inactive references must not block readiness in either list.
          done.at( checkRow ) = 0;
          slice.numRefIdx[list] = index;
          expectReady( refContext + " inactive", checkRow, true );
          slice.numRefIdx[list] = activeRefs;
          expectReady( refContext + " active again", checkRow, false );
          done.at( checkRow ) = ready;
        }
      }

      setReadyRows( height - 1 );
      expectReady( "bottom row", height - 1, true );
      expectReady( "one row beyond bottom clamps", height, true );
      expectReady( "well beyond bottom clamps", height + 5, true );
      for( int list = 0; list < NUM_REF_PIC_LIST_01; ++list )
      {
        for( int index = 0; index < activeRefs; ++index )
        {
          auto& done = *refs[list][index].m_tileColsDone;
          for( unsigned row = 0; row < height; ++row )
          {
            done.at( row ) = cols;
            const std::string name = "clamped L" + std::to_string( list ) + " ref=" + std::to_string( index )
                                   + " unpublished row=" + std::to_string( row );
            expectReady( name, height + 5, !prefixRequired && row != height - 1 );
            done.at( row ) = ready;
          }
        }
      }
      expectReady( "clamped full prefix restored", height + 5, true );

      // Picture has no counter-owning destructor; destroy() releases the vector just as in native picture teardown.
      for( auto& list : refs )
      {
        for( Picture& ref : list )
        {
          ref.destroy( false );
        }
      }
    }
  }
  return passed;
}

static bool test_MultiSliceDeblockingEdges()
{
  bool passed = true;
  for( const unsigned cols : { 1u, 3u } )
  {
    for( const unsigned count : { 1u, 3u } )
    {
      const auto sps = std::make_unique<SPS>();
      sps->CTUSize = 64;
      sps->log2MinCodingBlockSize = MIN_CU_LOG2;
      const auto pps = std::make_unique<PPS>();
      pps->log2CtuSize = 6;
      pps->picWidthInCtu = pps->picHeightInCtu = 6;
      pps->picWidthInLumaSamples = pps->picHeightInLumaSamples = 384;
      pps->numExpTileCols = cols;
      pps->numExpTileRows = 1;
      pps->tileColWidth.assign( cols, 6 / cols );
      pps->tileRowHeight = { 6 };
      pps->numSlicesInPic = count;
      pps->initTiles();
      pps->initRectSliceMap( nullptr );
      const unsigned maxQtSize[3] = { 64, 64, 64 };
      pps->pcv = new PreCalcValues( *sps, *pps, maxQtSize );
      const auto slice = std::make_unique<Slice>();
      slice->sps = sps.get();
      slice->pps = pps.get();
      for( const bool acrossSlices : { false, true } )
      {
        pps->loopFilterAcrossSlicesEnabled = acrossSlices;
        for( const bool acrossTiles : { false, true } )
        {
          pps->loopFilterAcrossTilesEnabled = acrossTiles;
          for( int y = 0; y < 384; y += 8 )
          {
            for( int x = 0; x < 384; x += 8 )
            {
              for( const ChannelType channel : { CH_L, CH_C } )
              {
                CodingUnit cu( VVENC_CHROMA_420, Area( x, y, 8, 8 ) );
                cu.slice = slice.get();
                cu.chType = channel;
                auto available = [&]( int nx, int ny )
                {
                  if( nx < 0 || ny < 0 ) return false;
                  const int addr = ( y / 64 ) * 6 + x / 64;
                  const int neighbor = ( ny / 64 ) * 6 + nx / 64;
                  return ( acrossSlices || pps->ctuToSliceIdx[addr] == pps->ctuToSliceIdx[neighbor] )
                      && ( acrossTiles || pps->getTileIdx( x / 64, y / 64 ) == pps->getTileIdx( nx / 64, ny / 64 ) );
                };
                slice->deblockingFilterDisable = false;
                const LFCUParam edges = xGetLoopfilterParam( cu );
                const std::string context = "MultiSliceMap deblocking edges cols=" + std::to_string( cols )
                  + " slices=" + std::to_string( count ) + " x=" + std::to_string( x ) + " y=" + std::to_string( y );
                passed = compare_value( context + " top", available( x, y - 1 ), edges.topEdge ) && passed;
                passed = compare_value( context + " left", available( x - 1, y ), edges.leftEdge ) && passed;
                slice->deblockingFilterDisable = true;
                const LFCUParam disabled = xGetLoopfilterParam( cu );
                passed = compare_value( context + " disabled top", false, disabled.topEdge ) && passed;
                passed = compare_value( context + " disabled left", false, disabled.leftEdge ) && passed;
              }
            }
          }
        }
      }
    }
  }
  return passed;
}

static bool test_MultiSliceMap()
{
  bool passed = true;
  for( const unsigned width : { 1u, 3u, 7u } )
  {
    for( const unsigned height : { 1u, 2u, 3u, 4u, 5u, 9u, 17u } )
    {
      for( unsigned count = 1; count <= height; ++count )
      {
        PPS pps;
        pps.log2CtuSize = 6;
        pps.picWidthInCtu = width;
        pps.picHeightInCtu = height;
        pps.picWidthInLumaSamples = width * 64;
        pps.picHeightInLumaSamples = height * 64;
        pps.numExpTileCols = pps.numExpTileRows = 1;
        pps.tileColWidth = { width };
        pps.tileRowHeight = { height };
        pps.numSlicesInPic = count;
        pps.initTiles();
        pps.initRectSliceMap( nullptr );
        pps.initRectSliceMap( nullptr );

        std::ostringstream context;
        context << "MultiSliceMap " << width << "x" << height << " slices=" << count;
        std::vector<unsigned> owners( width * height );
        unsigned startRow = 0;
        for( unsigned idx = 0; idx < count; ++idx )
        {
          const unsigned rows = height / count + ( idx < height % count ? 1 : 0 );
          const SliceMap& map = pps.sliceMap[idx];
          passed = compare_value( context.str() + " height", rows, pps.rectSlices[idx].sliceHeightInCtu ) && passed;
          passed = compare_value( context.str() + " CTU count", rows * width,
                                  static_cast<unsigned>( map.ctuAddrInSlice.size() ) ) && passed;
          for( unsigned local = 0; local < rows * width; ++local )
          {
            const unsigned addr = startRow * width + local;
            owners[addr] = idx;
            passed = compare_value<unsigned>( context.str() + " address", addr, map.ctuAddrInSlice[local] ) && passed;
            passed = compare_value( context.str() + " owner", idx, pps.ctuToSliceIdx[addr] ) && passed;
          }
          startRow += rows;
        }
        for( const bool acrossSlices : { false, true } )
        {
          pps.loopFilterAcrossSlicesEnabled = acrossSlices;
          for( const bool acrossTiles : { false, true } )
          {
            pps.loopFilterAcrossTilesEnabled = acrossTiles;
            for( int y = 0; y < height; ++y )
            {
              for( int x = 0; x < width; ++x )
              {
                for( int offY = -1; offY <= 1; ++offY )
                {
                  for( int offX = -1; offX <= 1; ++offX )
                  {
                    const int nx = x + offX;
                    const int ny = y + offY;
                    const bool inside = nx >= 0 && ny >= 0 && nx < width && ny < height;
                    const bool expected = inside && ( acrossSlices || owners[y * width + x] == owners[ny * width + nx] );
                    passed = compare_value( context.str() + " filter boundary", expected,
                                            pps.canFilterCtuBdry( x, y, offX, offY ) ) && passed;
                  }
                }
              }
            }
          }
        }
      }
    }
  }
  PPS pps;
  pps.log2CtuSize = 6;
  pps.picWidthInCtu = 4;
  pps.picHeightInCtu = 2;
  pps.picWidthInLumaSamples = 256;
  pps.picHeightInLumaSamples = 128;
  pps.numExpTileCols = 2;
  pps.numExpTileRows = 1;
  pps.tileColWidth = { 2, 2 };
  pps.tileRowHeight = { 2 };
  pps.numSlicesInPic = 1;
  pps.initTiles();
  pps.initRectSliceMap( nullptr );
  for( const bool acrossSlices : { false, true } )
  {
    pps.loopFilterAcrossSlicesEnabled = acrossSlices;
    for( const bool acrossTiles : { false, true } )
    {
      pps.loopFilterAcrossTilesEnabled = acrossTiles;
      passed = compare_value( "MultiSliceMap single-slice tile boundary", acrossTiles,
                              pps.canFilterCtuBdry( 1, 0, 1, 0 ) ) && passed;
      passed = compare_value( "MultiSliceMap single-slice inside tile", true,
                              pps.canFilterCtuBdry( 0, 0, 1, 0 ) ) && passed;
    }
  }
  struct TileCase
  {
    const char* name;
    std::vector<unsigned> widths, heights;
  };
  const TileCase tileCases[] = {
    { "vertical", { 2, 3 }, { 5 } },
    { "horizontal tiles", { 5 }, { 2, 3 } },
    { "grid", { 2, 3 }, { 2, 3 } },
    { "unequal grid", { 1, 3, 1 }, { 1, 4 } },
    { "more columns than CTU rows", { 1, 1, 1, 2 }, { 2 } },
    { "eight tiles in two CTU rows", { 1, 1, 1, 2 }, { 1, 1 } },
  };
  for( const TileCase& c : tileCases )
  {
    const unsigned width = std::accumulate( c.widths.begin(), c.widths.end(), 0u );
    const unsigned height = std::accumulate( c.heights.begin(), c.heights.end(), 0u );
    const unsigned cols = static_cast<unsigned>( c.widths.size() );
    const unsigned rows = static_cast<unsigned>( c.heights.size() );
    const unsigned numTiles = cols * rows;
    PPS tiledPps;
    tiledPps.log2CtuSize = 6;
    tiledPps.picWidthInCtu = width;
    tiledPps.picHeightInCtu = height;
    tiledPps.picWidthInLumaSamples = width * 64;
    tiledPps.picHeightInLumaSamples = height == 5 ? 272 : height * 64;
    tiledPps.numExpTileCols = cols;
    tiledPps.numExpTileRows = rows;
    tiledPps.tileColWidth.assign( c.widths.begin(), c.widths.end() );
    tiledPps.tileRowHeight.assign( c.heights.begin(), c.heights.end() );
    tiledPps.initTiles();
    passed = compare_value( std::string( c.name ) + " tile count", numTiles, tiledPps.getNumTiles() ) && passed;

    std::vector<unsigned> tileOwners( width * height );
    std::vector<std::vector<int>> tileAddresses( numTiles );
    unsigned startY = 0;
    for( unsigned tileY = 0; tileY < rows; ++tileY )
    {
      unsigned startX = 0;
      for( unsigned tileX = 0; tileX < cols; ++tileX )
      {
        const unsigned tileIdx = tileY * cols + tileX;
        for( unsigned y = startY; y < startY + c.heights[tileY]; ++y )
        {
          for( unsigned x = startX; x < startX + c.widths[tileX]; ++x )
          {
            const unsigned addr = y * width + x;
            tileOwners[addr] = tileIdx;
            tileAddresses[tileIdx].push_back( static_cast<int>( addr ) );
            passed = compare_value( std::string( c.name ) + " coordinate tile index", tileIdx,
                                    tiledPps.getTileIdx( x, y ) ) && passed;
            passed = compare_value( std::string( c.name ) + " raster tile index", tileIdx,
                                    tiledPps.getTileIdx( addr ) ) && passed;
          }
        }
        startX += c.widths[tileX];
      }
      startY += c.heights[tileY];
    }

    for( const unsigned count : { 1u, numTiles, 1u, numTiles } )
    {
      tiledPps.numSlicesInPic = count;
      std::vector<std::vector<int>> expectedMaps( count );
      for( unsigned tileIdx = 0; tileIdx < numTiles; ++tileIdx )
      {
        std::vector<int>& addresses = expectedMaps[count == 1 ? 0 : tileIdx];
        addresses.insert( addresses.end(), tileAddresses[tileIdx].begin(), tileAddresses[tileIdx].end() );
      }
      for( unsigned init = 0; init < 2; ++init )
      {
        tiledPps.initRectSliceMap( nullptr );
        std::ostringstream context;
        context << "MultiSliceMap " << c.name << " slices=" << count << " init=" << init;
        passed = compare_value( context.str() + " map count", count,
                                static_cast<unsigned>( tiledPps.sliceMap.size() ) ) && passed;
        passed = compare_value( context.str() + " rectangle count", count,
                                static_cast<unsigned>( tiledPps.rectSlices.size() ) ) && passed;
        passed = compare_value( context.str() + " ownership size", width * height,
                                static_cast<unsigned>( tiledPps.ctuToSliceIdx.size() ) ) && passed;
        if( tiledPps.sliceMap.size() != count || tiledPps.rectSlices.size() != count
            || tiledPps.ctuToSliceIdx.size() != width * height )
        {
          return false;
        }
        std::vector<unsigned> visits( width * height, 0 );
        for( unsigned idx = 0; idx < count; ++idx )
        {
          const std::string sliceContext = context.str() + " slice=" + std::to_string( idx );
          const SliceMap& map = tiledPps.sliceMap[idx];
          const RectSlice& rect = tiledPps.rectSlices[idx];
          passed = compare_value( sliceContext + " slice ID", idx, map.sliceID ) && passed;
          passed = compare_value( sliceContext + " first tile", idx, rect.tileIdx ) && passed;
          passed = compare_value( sliceContext + " width in tiles", count == 1 ? cols : 1u,
                                  rect.sliceWidthInTiles ) && passed;
          passed = compare_value( sliceContext + " height in tiles", count == 1 ? rows : 1u,
                                  rect.sliceHeightInTiles ) && passed;
          passed = compare_value( sliceContext + " slices in tile", 1u, rect.numSlicesInTile ) && passed;
          passed = compare_value( sliceContext + " height in CTUs", count == 1 ? height : c.heights[idx / cols],
                                  rect.sliceHeightInCtu ) && passed;
          const unsigned expectedSize = static_cast<unsigned>( expectedMaps[idx].size() );
          passed = compare_value( sliceContext + " CTU count", expectedSize, map.numCtuInSlice ) && passed;
          passed = compare_value( sliceContext + " address count", expectedSize,
                                  static_cast<unsigned>( map.ctuAddrInSlice.size() ) ) && passed;
          if( map.ctuAddrInSlice.size() == expectedSize )
          {
            passed = compare_values_1d( sliceContext + " tile-local raster traversal", expectedMaps[idx].data(),
                                        map.ctuAddrInSlice.data(), expectedSize ) && passed;
          }
          for( const int addr : map.ctuAddrInSlice )
          {
            const bool inside = addr >= 0 && static_cast<unsigned>( addr ) < width * height;
            passed = compare_value( sliceContext + " address in picture", true, inside ) && passed;
            if( inside )
            {
              ++visits[addr];
              passed = compare_value( sliceContext + " CTU owner", idx, tiledPps.ctuToSliceIdx[addr] ) && passed;
            }
          }
        }
        for( unsigned addr = 0; addr < width * height; ++addr )
        {
          passed = compare_value( context.str() + " full coverage exactly once", 1u, visits[addr] ) && passed;
          passed = compare_value( context.str() + " raster ownership", count == 1 ? 0u : tileOwners[addr],
                                  tiledPps.ctuToSliceIdx[addr] ) && passed;
        }
        for( const bool acrossSlices : { false, true } )
        {
          tiledPps.loopFilterAcrossSlicesEnabled = acrossSlices;
          for( const bool acrossTiles : { false, true } )
          {
            tiledPps.loopFilterAcrossTilesEnabled = acrossTiles;
            for( int y = 0; y < static_cast<int>( height ); ++y )
            {
              for( int x = 0; x < static_cast<int>( width ); ++x )
              {
                for( int offY = -1; offY <= 1; ++offY )
                {
                  for( int offX = -1; offX <= 1; ++offX )
                  {
                    if( offX == 0 && offY == 0 )
                    {
                      continue;
                    }
                    const int nx = x + offX;
                    const int ny = y + offY;
                    const bool inside = nx >= 0 && ny >= 0 && nx < static_cast<int>( width )
                                        && ny < static_cast<int>( height );
                    const bool sameTile = inside && tileOwners[y * width + x] == tileOwners[ny * width + nx];
                    const bool expected = inside && ( sameTile || ( acrossTiles && ( count == 1 || acrossSlices ) ) );
                    std::ostringstream filterContext;
                    filterContext << context.str() << " filter (" << x << "," << y << ") offset=(" << offX << ","
                                  << offY << ") acrossTiles=" << acrossTiles << " acrossSlices=" << acrossSlices;
                    passed = compare_value( filterContext.str(), expected,
                                            tiledPps.canFilterCtuBdry( x, y, offX, offY ) ) && passed;
                  }
                }
              }
            }
          }
        }
      }
    }
  }
  passed = test_MultiSliceRefCtuLineReady() && passed;
  passed = test_MultiSliceDeblockingEdges() && passed;
  passed = test_RectSliceCtuHeightMap() && passed;
  return test_CompleteTileRectSliceMap() && passed;
}

static bool test_CtuEncodeCompletionOrder()
{
  CtuEncodeCompletion completion;
  bool passed = true;
  // Independent tiles may finish the last raster CTU before any other CTU.
  const unsigned order[] = { 7, 3, 6, 1, 4, 2, 5, 0 };
  for( unsigned count : { 8u, 1u, 8u } )
  {
    completion.reset( count );
    passed = compare_value( "QpaHistoryPublication reset blocks", true, completion.done.isBlocked() ) && passed;
    std::array<unsigned, 8> visits{};
    for( unsigned idx = 0; idx < count; ++idx )
    {
      ++visits[count == 1 ? 0 : order[idx]];
      completion.complete();
      passed = compare_value( "QpaHistoryPublication aggregate, not last raster CTU", idx + 1 < count,
                              completion.done.isBlocked() ) && passed;
    }
    if( count == 8 )
      for( unsigned visitsPerCtu : visits )
        passed = compare_value( "QpaHistoryPublication whole-picture coverage", 1u, visitsPerCtu ) && passed;
  }
  return passed;
}

struct QpaHistoryWorkerState
{
  static constexpr unsigned NUM_WORKERS = 4;
  CtuEncodeCompletion completion;
  std::array<unsigned, NUM_WORKERS> history{};
  std::array<int, NUM_WORKERS> workerIds{};
  std::atomic<unsigned> arrived{ 0 };
  std::atomic_bool timedOut{ false };
  bool publishedWrites = false;
  unsigned generation = 0;
};

struct QpaHistoryWorkerParam
{
  QpaHistoryWorkerState* state;
  unsigned ctu;
};

static bool test_CtuEncodeCompletionWrites()
{
  VVEncCfg cfg;
  vvenc_config_default( &cfg );
  QpaHistoryWorkerState state;
  WaitCounter done;
  NoMallocThreadPool pool( QpaHistoryWorkerState::NUM_WORKERS, "QpaHistoryWrites", &cfg );
  static auto encode = []( int workerId, void* taskParam )
  {
    const auto& param = *static_cast<QpaHistoryWorkerParam*>( taskParam );
    auto& state = *param.state;
    // Rendezvous BEFORE ordinary writes, to ensure distinct workers without publishing those writes.
    state.arrived.fetch_add( 1, std::memory_order_relaxed );
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds( 3 );
    while( state.arrived.load( std::memory_order_relaxed ) != QpaHistoryWorkerState::NUM_WORKERS )
    {
      if( std::chrono::steady_clock::now() >= deadline )
      {
        state.timedOut = true;
        break;
      }
      std::this_thread::yield();
    }
    state.history[param.ctu] = state.generation * 100 + param.ctu + 1;
    state.workerIds[param.ctu] = workerId;
    state.completion.complete();
    return true;
  };
  static auto publish = []( int, void* taskParam )
  {
    auto& state = *static_cast<QpaHistoryWorkerState*>( taskParam );
    state.publishedWrites = true;
    std::set<int> workers;
    for( unsigned ctu = 0; ctu < QpaHistoryWorkerState::NUM_WORKERS; ++ctu )
    {
      state.publishedWrites &= state.history[ctu] == state.generation * 100 + ctu + 1;
      workers.insert( state.workerIds[ctu] );
    }
    state.publishedWrites &= workers.size() == QpaHistoryWorkerState::NUM_WORKERS;
    return true;
  };
  bool passed = true;
  for( unsigned generation = 1; generation <= 2; ++generation )
  {
    state.generation = generation;
    state.arrived = 0;
    state.timedOut = false;
    state.publishedWrites = false;
    state.history.fill( 0 );
    state.workerIds.fill( -1 );
    state.completion.reset( QpaHistoryWorkerState::NUM_WORKERS );
    Barrier start;
    std::array<QpaHistoryWorkerParam, QpaHistoryWorkerState::NUM_WORKERS> params;
    for( unsigned ctu = 0; ctu < QpaHistoryWorkerState::NUM_WORKERS; ++ctu )
    {
      params[ctu] = { &state, ctu };
      pool.addBarrierTask( encode, &params[ctu], &done, nullptr, { &start } );
    }
    // This consumer reads ordinary, disjoint writes through the encode barrier, not a per-worker join.
    pool.addBarrierTask( publish, &state, &done, nullptr, { &state.completion.done } );
    start.unlock();
    pool.signalProgress();
    done.wait();
    passed = compare_value( "QpaHistoryPublication worker rendezvous", false, state.timedOut.load() ) && passed;
    passed = compare_value( "QpaHistoryPublication acquires every worker's ordinary writes", true,
                            state.publishedWrites ) && passed;
    passed = compare_value( "QpaHistoryPublication drained completion", false, state.completion.done.isBlocked() ) && passed;
  }
  return passed;
}

struct QpaHistoryLifetimeState
{
  CtuEncodeCompletion completion;
  Picture pic;
  std::mutex gopMutex;
  std::mutex startedMutex;
  std::condition_variable startedCond;
  bool publicationStarted = false;
  bool publicationParamDeleted = false;
  bool orderedFinish = false;
  std::atomic_bool finalized{ false };
};

struct QpaHistoryLifetimeParam
{
  QpaHistoryLifetimeState* state;
  ~QpaHistoryLifetimeParam() { state->publicationParamDeleted = true; }
};

static bool test_QpaHistoryPublicationLifetime()
{
  VVEncCfg cfg;
  vvenc_config_default( &cfg );
  QpaHistoryLifetimeState state;
  WaitCounter ctuTasksDone, finishDone;
  NoMallocThreadPool pool( 2, "QpaHistoryLifetime", &cfg );
  static auto publish = []( int, void* taskParam )
  {
    auto* param = static_cast<QpaHistoryLifetimeParam*>( taskParam );
    auto& state = *param->state;
    {
      std::lock_guard<std::mutex> lock( state.startedMutex );
      state.publicationStarted = true;
      state.startedCond.notify_one();
    }
    {
      std::lock_guard<std::mutex> lock( state.gopMutex );
      state.pic.qpaHistoryReady = true;
    }
    delete param;
    return true;
  };
  static auto finish = []( int, void* taskParam )
  {
    auto& state = *static_cast<QpaHistoryLifetimeState*>( taskParam );
    {
      std::lock_guard<std::mutex> lock( state.gopMutex );
      state.orderedFinish = state.pic.qpaHistoryReady && state.publicationParamDeleted;
      state.pic.isReconstructed = true;
    }
    state.finalized = true;
    return true;
  };
  bool passed = true;
  for( unsigned generation = 0; generation < 2; ++generation )
  {
    passed = compare_value( "QpaHistoryPublication Picture constructor/reset", false, state.pic.qpaHistoryReady ) && passed;
    state.publicationStarted = false;
    state.publicationParamDeleted = false;
    state.orderedFinish = false;
    state.finalized = false;
    state.completion.reset( 1 );
    std::unique_lock<std::mutex> gopLock( state.gopMutex );
    pool.addBarrierTask( publish, new QpaHistoryLifetimeParam{ &state }, &ctuTasksDone, nullptr,
                         { &state.completion.done } );
    passed = compare_value( "QpaHistoryPublication queued task is counted", true, ctuTasksDone.isBlocked() ) && passed;
    pool.addBarrierTask( finish, &state, &finishDone, nullptr, { &ctuTasksDone.done } );
    state.completion.complete();
    pool.signalProgress();
    {
      std::unique_lock<std::mutex> startedLock( state.startedMutex );
      const bool started = state.startedCond.wait_for( startedLock, std::chrono::seconds( 3 ),
                                                       [&state] { return state.publicationStarted; } );
      passed = compare_value( "QpaHistoryPublication task started", true, started ) && passed;
    }
    passed = compare_value( "QpaHistoryPublication running task remains counted", true, ctuTasksDone.isBlocked() ) && passed;
    passed = compare_value( "QpaHistoryPublication finish stays blocked", true, finishDone.isBlocked() ) && passed;
    passed = compare_value( "QpaHistoryPublication no premature finalization", false, state.finalized.load() ) && passed;
    passed = compare_value( "QpaHistoryPublication no publication outside GOP mutex", false, state.pic.qpaHistoryReady ) && passed;
    gopLock.unlock();
    finishDone.wait();
    ctuTasksDone.wait();
    passed = compare_value( "QpaHistoryPublication deleted parameter before finalization", true, state.orderedFinish ) && passed;
    passed = compare_value( "QpaHistoryPublication finalized after publication", true, state.finalized.load() ) && passed;
    state.pic.reset();
  }
  return passed;
}

static bool test_QpaHistoryPublication()
{
  bool passed = test_CtuEncodeCompletionOrder();
  passed = test_CtuEncodeCompletionWrites() && passed;
  return test_QpaHistoryPublicationLifetime() && passed;
}

namespace vvenc {

struct EncGOPIfpAdmissionTest
{
  class AdmissionStage : public EncGOP
  {
  public:
    explicit AdmissionStage( MsgLog& msg ) : EncGOP( msg ) {}
    using EncStage::canRunStage;
    using EncStage::isFlushing;

  protected:
    void initPicture( Picture* ) override {}
  };

  enum class StageWait { NoQueue, BelowThresholdWork, BelowThresholdOutput, ThresholdWork, FlushWork };

  MsgLog msg;
  VVEncCfg cfg;
  std::array<GOPEntry, 4> entries;
  std::array<Picture, 4> pics;
  std::array<Slice, 4> slices;
  std::vector<std::unique_ptr<EncPicture>> heldEncoders;
  std::vector<std::unique_ptr<PicShared>> stageShared;
  bool passed = true;
  AdmissionStage gop;

  EncGOPIfpAdmissionTest() : gop( msg )
  {
    vvenc_config_default( &cfg );
    cfg.m_numSlicesInPic = 2;
    cfg.m_ifpLines = 1;
    cfg.m_ifp = 1;
    cfg.m_numThreads = 2;
    cfg.m_maxParallelFrames = 2;
    cfg.m_usePerceptQPA = true;
    cfg.m_internalUsePerceptQPATempFiltISlice = 2;
    cfg.m_salienceBasedOpt = true;
    cfg.m_alf = 0;
    cfg.m_rateCap = false;
    gop.m_pcEncCfg = &cfg;
    const int pocs[] = { 0, 16, 8, 24 };
    for( unsigned idx = 0; idx < pics.size(); ++idx )
    {
      entries[idx].setDefaultGOPEntry();
      entries[idx].m_codingNum = idx;
      pics[idx].gopEntry = &entries[idx];
      pics[idx].poc = pocs[idx];
      pics[idx].TLayer = idx == 2 ? 1 : 0;
      pics[idx].slices.push_back( &slices[idx] );
      slices[idx].pic = &pics[idx];
      slices[idx].sliceType = idx == 0 ? VVENC_I_SLICE : idx == 2 ? VVENC_B_SLICE : VVENC_P_SLICE;
    }
    slices[1].numRefIdx[0] = 1;
    slices[1].refPicList[0][0] = &pics[0];
    slices[2].numRefIdx[0] = slices[2].numRefIdx[1] = 1;
    slices[2].refPicList[0][0] = &pics[0];
    slices[2].refPicList[1][0] = &pics[1];
    pics[0].hasEncoderReservation = true;
    gop.m_procList = { &pics[1], &pics[2] };
    gop.m_gopEncListOutput = { &pics[0], &pics[1], &pics[2] };
    for( unsigned idx = 0; idx < 2; ++idx )
      gop.m_freePicEncoderList.push_back( new EncPicture );
    setFreeEncoders( 1 );
  }

  ~EncGOPIfpAdmissionTest()
  {
    setFreeEncoders( 2 );
    gop.m_procList.clear();
    gop.m_gopEncListOutput.clear();
    gop.freePicList();
    // freePicList destroys stage pictures without releasing their shared references.
    for( auto& shared : stageShared )
      if( shared->isUsed() ) shared->decUsed();
  }

  void addStagePictures( unsigned count, bool flush )
  {
    std::array<int16_t, 16 * 16> pixels{};
    vvencYUVBuffer input{};
    input.planes[0] = { pixels.data(), 16, 16, 16 };
    for( unsigned idx = 0; idx < count; ++idx )
    {
      stageShared.emplace_back( new PicShared );
      PicShared& shared = *stageShared.back();
      shared.create( -1, CHROMA_400, Size( 16, 16 ), false, true );
      shared.reuse( idx, &input );
      shared.m_gopEntry.m_codingNum = idx;
      shared.m_gopEntry.m_isValid = true;
      gop.addPicSorted( &shared, flush );
      expect( "stage queue holds shared picture", true, shared.isUsed() );
    }
  }

  void setFreeEncoders( unsigned count )
  {
    while( gop.m_freePicEncoderList.size() > count )
    {
      heldEncoders.emplace_back( gop.m_freePicEncoderList.front() );
      gop.m_freePicEncoderList.pop_front();
    }
    while( gop.m_freePicEncoderList.size() < count )
    {
      gop.m_freePicEncoderList.push_back( heldEncoders.back().release() );
      heldEncoders.pop_back();
    }
  }

  void expect( const std::string& name, bool expected, bool actual )
  {
    passed = compare_value( "QpaHistoryAdmission " + name, expected, actual ) && passed;
  }

  Picture* firstReady() const
  {
    const auto it = std::find_if( gop.m_procList.begin(), gop.m_procList.end(),
                                 [this]( const Picture* pic ) { return gop.xIsPictureReady( *pic ); } );
    return it == gop.m_procList.end() ? nullptr : *it;
  }

  static bool testAdmissionOrder()
  {
    EncGOPIfpAdmissionTest t;
    auto& p0 = t.pics[0];
    auto& p16 = t.pics[1];
    auto& p8 = t.pics[2];
    t.expect( "cap two has one running encoder", false, t.gop.xEncodersFinished() );
    t.expect( "POC16 waits for earlier TL0 history", false, t.gop.xIsPictureReady( p16 ) );
    t.expect( "POC8 waits for unreserved L1 producer", false, t.gop.xIsPictureReady( p8 ) );
    t.expect( "blocked list has no first eligible picture", true, t.firstReady() == nullptr );
    t.expect( "blocked list cannot use free capacity", false, t.gop.xHasRunnablePictures() );
    t.expect( "blocked list cannot make IFP progress", false, t.gop.xIfpProgressReady() );
    p0.qpaHistoryReady = true;
    t.expect( "history admits POC16 before reconstruction", true, t.gop.xIsPictureReady( p16 ) );
    t.expect( "history does not reserve POC16 for POC8", false, t.gop.xIsPictureReady( p8 ) );
    t.expect( "first eligible remains POC16", true, t.firstReady() == &p16 );
    t.gop.m_procList = { &p8, &p16 };
    t.expect( "find_if skips blocked head without reordering", true, t.firstReady() == &p16 );
    t.expect( "runnable search includes eligible picture after blocked head", true, t.gop.xHasRunnablePictures() );
    t.gop.m_procList = { &p16, &p8 };
    t.expect( "history makes pending work runnable", true, t.gop.xHasRunnablePictures() );
    t.expect( "history permits IFP progress", true, t.gop.xIfpProgressReady() );
    p16.qpaHistoryReady = true;
    t.expect( "producer history alone cannot admit POC8", false, t.gop.xIsPictureReady( p8 ) );
    p16.hasEncoderReservation = true;
    t.expect( "reserved POC16 admits POC8", true, t.gop.xIsPictureReady( p8 ) );
    t.expect( "two eligible pictures retain list order", true, t.firstReady() == &p16 );
    t.gop.m_procList = { &p8, &p16 };
    t.expect( "find_if does not sort by POC or coding number", true, t.firstReady() == &p8 );
    t.gop.m_procList = { &p16, &p8 };
    t.gop.m_procList.pop_front();
    t.expect( "next eligible after POC16 removal is POC8", true, t.firstReady() == &p8 );
    t.expect( "POC0 still running", false, p0.isReconstructed );
    t.expect( "POC16 still running", false, p16.isReconstructed );
    return t.passed;
  }

  static bool testReferences()
  {
    EncGOPIfpAdmissionTest t;
    auto& p0 = t.pics[0];
    auto& p16 = t.pics[1];
    auto& p8 = t.pics[2];
    auto& inactive = t.pics[3];
    auto& slice = t.slices[2];
    p0.qpaHistoryReady = true;
    p16.hasEncoderReservation = true;
    slice.numRefIdx[0] = slice.numRefIdx[1] = 2;
    for( int list = 0; list < NUM_REF_PIC_LIST_01; ++list )
    {
      slice.refPicList[list][1] = slice.refPicList[list][0];
      slice.refPicList[list][2] = &inactive;
    }
    t.expect( "duplicate active references and inactive entries", true, t.gop.xIsPictureReady( p8 ) );
    for( int list = 0; list < NUM_REF_PIC_LIST_01; ++list )
    {
      Picture* saved = slice.refPicList[list][1];
      slice.refPicList[list][1] = &inactive;
      t.expect( "checks every active entry in L" + std::to_string( list ), false, t.gop.xIsPictureReady( p8 ) );
      slice.refPicList[list][1] = saved;
    }
    p0.hasEncoderReservation = false;
    t.expect( "unreserved L0 blocks despite reserved L1", false, t.gop.xIsPictureReady( p8 ) );
    p0.isReconstructed = true;
    t.expect( "terminal L0 accepts false reservation", true, t.gop.xIsPictureReady( p8 ) );
    p16.hasEncoderReservation = false;
    p16.qpaHistoryReady = true;
    t.expect( "unreserved L1 blocks despite reconstructed L0", false, t.gop.xIsPictureReady( p8 ) );
    p16.isReconstructed = true;
    t.expect( "terminal L1 accepts false reservation", true, t.gop.xIsPictureReady( p8 ) );
    slice.sliceType = VVENC_I_SLICE;
    slice.numRefIdx[0] = slice.numRefIdx[1] = 0;
    slice.refPicList[0][0] = slice.refPicList[1][0] = &inactive;
    t.expect( "all-intra active reference gate is vacuous", true, t.gop.xIsPictureReady( p8 ) );
    p8.TLayer = 0;
    p0.isReconstructed = p0.qpaHistoryReady = false;
    t.expect( "all-intra still observes independent TL0 history", false, t.gop.xIsPictureReady( p8 ) );
    p0.qpaHistoryReady = true;
    t.expect( "all-intra admits published history", true, t.gop.xIsPictureReady( p8 ) );
    slice.sliceType = VVENC_B_SLICE;
    slice.numRefIdx[1] = 1;
    p8.TLayer = 1;
    for( unsigned mode = 0; mode < 3; ++mode )
    {
      t.cfg.m_usePerceptQPA = mode != 0;
      t.cfg.m_internalUsePerceptQPATempFiltISlice = mode == 1 ? 1 : 2;
      t.cfg.m_salienceBasedOpt = mode != 2;
      t.expect( "source gate independent of QPA mode " + std::to_string( mode ), false,
                t.gop.xIsPictureReady( p8 ) );
    }
    slice.refPicList[1][0] = &p16;
    p0.isReconstructed = true;
    p16.isReconstructed = false;
    p16.hasEncoderReservation = true;
    t.cfg.m_ifp = 0;
    t.expect( "non-IFP reconstruction gate survives reservation", false, t.gop.xIsPictureReady( p8 ) );
    p16.isReconstructed = true;
    t.expect( "non-IFP reconstructed references admitted", true, t.gop.xIsPictureReady( p8 ) );
    return t.passed;
  }

  static bool testHistoryScope()
  {
    EncGOPIfpAdmissionTest t;
    auto& earlier = t.pics[0];
    auto& candidate = t.pics[1];
    auto& other = t.pics[2];
    auto& later = t.pics[3];
    t.slices[1].numRefIdx[0] = 0;
    t.slices[1].sliceType = VVENC_I_SLICE;
    earlier.poc = 32;
    other.TLayer = 1;
    t.entries[2].m_codingNum = -1;
    t.gop.m_gopEncListOutput = { &later, &other, &candidate, &earlier };
    t.expect( "history uses coding number rather than POC or output position", false,
              t.gop.xIsPictureReady( candidate ) );
    earlier.qpaHistoryReady = true;
    t.expect( "non-TL0, self and later coding numbers are ignored", true, t.gop.xIsPictureReady( candidate ) );
    other.TLayer = 0;
    t.entries[2].m_codingNum = t.entries[1].m_codingNum;
    t.expect( "equal coding number is not earlier history", true, t.gop.xIsPictureReady( candidate ) );
    t.entries[2].m_codingNum = 0;
    t.expect( "every earlier TL0 must publish history", false, t.gop.xIsPictureReady( candidate ) );
    other.qpaHistoryReady = true;
    t.expect( "all earlier TL0 publications suffice", true, t.gop.xIsPictureReady( candidate ) );
    earlier.qpaHistoryReady = false;
    earlier.isReconstructed = true;
    t.expect( "terminal earlier TL0 needs no history flag", true, t.gop.xIsPictureReady( candidate ) );
    earlier.isReconstructed = other.qpaHistoryReady = false;
    candidate.TLayer = 1;
    t.expect( "non-TL0 candidate bypasses history", true, t.gop.xIsPictureReady( candidate ) );
    candidate.TLayer = 0;
    for( unsigned mode = 0; mode < 3; ++mode )
    {
      t.cfg.m_usePerceptQPA = mode != 0;
      t.cfg.m_internalUsePerceptQPATempFiltISlice = mode == 1 ? 1 : 2;
      t.cfg.m_salienceBasedOpt = mode != 2;
      t.expect( "disabled history prerequisite " + std::to_string( mode ), true,
                t.gop.xIsPictureReady( candidate ) );
    }
    return t.passed;
  }

  static bool testLegacyScope()
  {
    struct Scope { unsigned slices; int ifp; int lines; const char* name; };
    const Scope scopes[] = { { 2, 0, 0, "C" }, { 2, 1, 0, "D" },
                             { 1, 0, 0, "Ns1 serial" }, { 1, 1, 1, "Ns1 IFP" } };
    bool passed = true;
    for( const auto& scope : scopes )
    {
      EncGOPIfpAdmissionTest t;
      t.cfg.m_numSlicesInPic = scope.slices;
      t.cfg.m_ifp = scope.ifp;
      t.cfg.m_ifpLines = scope.lines;
      auto& p0 = t.pics[0];
      auto& p16 = t.pics[1];
      auto& p8 = t.pics[2];
      const std::string name = std::string( scope.name ) + " ";
      p0.qpaHistoryReady = true;
      t.expect( name + "reserved reference preserves old readiness", scope.slices == 1 && scope.ifp != 0,
                t.gop.xIsPictureReady( p16 ) );
      p0.isReconstructed = true;
      t.expect( name + "reconstructed reference admits TL0", true, t.gop.xIsPictureReady( p16 ) );
      t.expect( name + "unreserved producer preserves old IFP scope", scope.ifp != 0,
                t.gop.xIsPictureReady( p8 ) );
      p16.hasEncoderReservation = true;
      t.expect( name + "reservation does not replace non-IFP reconstruction", scope.ifp != 0,
                t.gop.xIsPictureReady( p8 ) );
      p16.isReconstructed = true;
      t.expect( name + "reconstructed producers admitted", true, t.gop.xIsPictureReady( p8 ) );
      t.slices[1].numRefIdx[0] = 0;
      p16.isReconstructed = p16.hasEncoderReservation = false;
      p0.isReconstructed = false;
      t.expect( name + "history is not early accepted outside E", scope.slices == 1,
                t.gop.xIsPictureReady( p16 ) );
      p0.isReconstructed = true;
      p0.qpaHistoryReady = false;
      t.expect( name + "terminal TL0 accepted without publication", true, t.gop.xIsPictureReady( p16 ) );
      passed = t.passed && passed;
    }
    return passed;
  }

  static bool testProgressPredicates()
  {
    EncGOPIfpAdmissionTest t;
    auto& front = t.pics[0];
    auto& producer = t.pics[1];
    auto& consumer = t.pics[2];
    t.gop.m_procList.clear();
    t.gop.m_gopEncListOutput.clear();
    for( unsigned free : { 0u, 1u, 2u } )
    {
      t.setFreeEncoders( free );
      t.expect( "empty processing list is not runnable", false, t.gop.xHasRunnablePictures() );
      t.expect( "empty output and processing lists progress only when all finished", free == 2,
                t.gop.xIfpProgressReady() );
    }
    t.cfg.m_numThreads = 0;
    t.expect( "actual wait returns false when all encoders finished", false, t.gop.waitForFreeEncoders() );
    t.cfg.m_numThreads = 2;
    t.setFreeEncoders( 1 );
    t.gop.m_gopEncListOutput = { &front, &producer };
    producer.isReconstructed = true;
    t.expect( "later reconstructed output cannot bypass front", false, t.gop.xIfpProgressReady() );
    front.qpaHistoryReady = true;
    t.expect( "front history is not terminal output", false, t.gop.xIfpProgressReady() );
    t.setFreeEncoders( 0 );
    front.isReconstructed = true;
    t.expect( "ordered output progresses with no free encoder", true, t.gop.xIfpProgressReady() );
    front.isReconstructed = producer.isReconstructed = false;
    t.gop.m_gopEncListOutput.clear();
    t.gop.m_procList = { &consumer };
    t.setFreeEncoders( 1 );
    t.expect( "consumer not ready despite free capacity", false, t.gop.xHasRunnablePictures() );
    t.expect( "free capacity alone cannot satisfy progress", false, t.gop.xIfpProgressReady() );
    producer.hasEncoderReservation = true;
    t.expect( "free encoder plus eligible consumer is runnable", true, t.gop.xHasRunnablePictures() );
    t.expect( "free encoder plus eligible consumer permits progress", true, t.gop.xIfpProgressReady() );
    t.setFreeEncoders( 0 );
    t.expect( "eligibility independent of available encoder", true, t.gop.xIsPictureReady( consumer ) );
    t.expect( "eligible consumer needs free encoder", false, t.gop.xHasRunnablePictures() );
    t.expect( "eligible consumer alone cannot satisfy progress", false, t.gop.xIfpProgressReady() );
    producer.hasEncoderReservation = false;
    t.setFreeEncoders( 2 );
    t.expect( "all finished does not imply runnable consumer", false, t.gop.xHasRunnablePictures() );
    t.expect( "all finished permits progress with blocked consumer", true, t.gop.xIfpProgressReady() );
    return t.passed;
  }

  static bool testPictureReset()
  {
    EncGOPIfpAdmissionTest t;
    Picture pic;
    t.expect( "constructor clears history", false, pic.qpaHistoryReady );
    t.expect( "constructor clears reservation", false, pic.hasEncoderReservation );
    for( unsigned generation = 0; generation < 2; ++generation )
    {
      pic.qpaHistoryReady = pic.hasEncoderReservation = pic.isReconstructed = true;
      pic.reset();
      t.expect( "reset clears history", false, pic.qpaHistoryReady );
      t.expect( "reset clears reservation", false, pic.hasEncoderReservation );
      t.expect( "reset clears terminal reconstruction", false, pic.isReconstructed );
    }
    return t.passed;
  }

  static bool testActualWait( bool alreadyPublished, StageWait stageWait = StageWait::NoQueue )
  {
    EncGOPIfpAdmissionTest t;
    const bool belowThreshold = stageWait == StageWait::BelowThresholdWork || stageWait == StageWait::BelowThresholdOutput;
    std::string name = alreadyPublished ? "pre-published wait " : "notified wait ";
    switch( stageWait )
    {
    case StageWait::BelowThresholdWork:   name = "below-threshold runnable wait "; break;
    case StageWait::BelowThresholdOutput: name = "below-threshold ordered-output wait "; break;
    case StageWait::ThresholdWork:        name = "threshold pre-published wait "; break;
    case StageWait::FlushWork:            name = "flush pre-published wait "; break;
    default: break;
    }
    if( stageWait != StageWait::NoQueue )
    {
      t.gop.initStage( t.cfg, 2, 0, false, false, true );
      AccessUnitList auList;
      const bool flush = stageWait == StageWait::FlushWork;
      if( flush )
      {
        t.expect( name + "empty flush makes no progress", false, t.gop.runStage( true, auList ) );
        t.expect( name + "empty flush cannot run", false, t.gop.canRunStage( true ) );
      }
      t.addStagePictures( stageWait == StageWait::ThresholdWork ? 2 : 1, flush );
      t.expect( name + "nonflush queue threshold", stageWait == StageWait::ThresholdWork, t.gop.canRunStage( false ) );
      t.expect( name + "actual stage readiness", !belowThreshold, t.gop.canRunStage( t.gop.isFlushing() ) );
      if( belowThreshold )
        t.expect( name + "runStage cannot consume progress", false, t.gop.runStage( false, auList ) );
      if( stageWait == StageWait::BelowThresholdOutput )
      {
        t.gop.m_procList.clear();
        t.pics[0].hasEncoderReservation = false;
        t.pics[0].isReconstructed = true;
      }
    }
    if( alreadyPublished )
    {
      std::lock_guard<std::mutex> lock( t.gop.m_gopEncMutex );
      t.pics[0].qpaHistoryReady = true;
      t.gop.m_gopEncCond.notify_all();
    }
    std::mutex mutex;
    std::condition_variable cond;
    bool started = false, done = false, result = false, threw = false;
    std::thread waiter( [&] {
      {
        std::lock_guard<std::mutex> lock( mutex );
        started = true;
        cond.notify_all();
      }
      try
      {
        result = t.gop.waitForFreeEncoders();
      }
      catch( ... )
      {
        threw = true;
      }
      {
        std::lock_guard<std::mutex> lock( mutex );
        done = true;
        cond.notify_all();
      }
    } );
    const auto waitDone = [&]( std::chrono::milliseconds timeout ) {
      std::unique_lock<std::mutex> lock( mutex );
      return cond.wait_for( lock, timeout, [&] { return done; } );
    };
    {
      std::unique_lock<std::mutex> lock( mutex );
      t.expect( name + "worker starts within deadline", true,
                cond.wait_for( lock, std::chrono::seconds( 3 ), [&] { return started; } ) );
    }
    if( !alreadyPublished )
    {
      for( unsigned notification = 0; notification < 4; ++notification )
      {
        {
          std::lock_guard<std::mutex> lock( t.gop.m_gopEncMutex );
          t.expect( name + "predicate false before publication", false, t.gop.xIfpProgressReady() );
          t.gop.m_gopEncCond.notify_all();
        }
        const bool woke = waitDone( std::chrono::milliseconds( 25 ) );
        t.expect( name + "spurious notification cannot return", false, woke );
        if( woke ) break;
      }
      {
        std::lock_guard<std::mutex> lock( t.gop.m_gopEncMutex );
        t.pics[0].qpaHistoryReady = true;
        t.gop.m_gopEncCond.notify_all();
      }
    }
    if( belowThreshold )
    {
      for( unsigned notification = 0; notification < 4; ++notification )
      {
        {
          std::lock_guard<std::mutex> lock( t.gop.m_gopEncMutex );
          t.expect( name + "encoders still running", false, t.gop.xEncodersFinished() );
          t.expect( name + "IFP progress already ready", true, t.gop.xIfpProgressReady() );
          t.expect( name + "runnable work versus output-only progress", stageWait == StageWait::BelowThresholdWork,
                    t.gop.xHasRunnablePictures() );
          t.gop.m_gopEncCond.notify_all();
        }
        const bool woke = waitDone( std::chrono::milliseconds( 25 ) );
        t.expect( name + "wait stays blocked despite ready progress", false, woke );
        if( woke ) break;
      }
      {
        std::lock_guard<std::mutex> lock( t.gop.m_gopEncMutex );
        t.pics[0].hasEncoderReservation = false;
        t.pics[0].isReconstructed = true;
        t.setFreeEncoders( 2 );
        t.gop.m_gopEncCond.notify_all();
      }
    }
    const bool completed = waitDone( std::chrono::seconds( 3 ) );
    t.expect( name + ( belowThreshold ? "actual wait completes after terminal drain" : "actual wait completes without producer finish" ),
              true, completed );
    if( !completed )
    {
      {
        std::lock_guard<std::mutex> lock( t.gop.m_gopEncMutex );
        for( auto& pic : t.pics )
          pic.qpaHistoryReady = pic.hasEncoderReservation = pic.isReconstructed = true;
        t.setFreeEncoders( 2 );
      }
      bool rescued = false;
      for( unsigned attempt = 0; attempt < 30 && !rescued; ++attempt )
      {
        {
          std::lock_guard<std::mutex> lock( t.gop.m_gopEncMutex );
          t.gop.m_gopEncCond.notify_all();
        }
        rescued = waitDone( std::chrono::milliseconds( 100 ) );
      }
      // A broken wait must not hang the harness on an unbounded thread join.
      if( !rescued )
      {
        std::cerr << "QpaHistoryAdmission " << name << "rescue deadline exceeded\n";
        std::abort();
      }
    }
    waiter.join();
    t.expect( name + "does not throw", false, threw );
    t.expect( name + "returns true after waiting", true, result );
    if( completed )
    {
      std::lock_guard<std::mutex> lock( t.gop.m_gopEncMutex );
      if( belowThreshold )
      {
        t.expect( name + "all encoders drained", true, t.gop.xEncodersFinished() );
        t.expect( name + "stage remains below threshold", false, t.gop.canRunStage( t.gop.isFlushing() ) );
      }
      else
      {
        t.expect( name + "producer remains unreconstructed", false, t.pics[0].isReconstructed );
        t.expect( name + "pending producer remains unreserved", false, t.pics[1].hasEncoderReservation );
        t.expect( name + "not all encoders finished", false, t.gop.xEncodersFinished() );
        t.expect( name + "history makes POC16 runnable", true, t.gop.xHasRunnablePictures() );
        t.expect( name + "POC8 remains blocked", false, t.gop.xIsPictureReady( t.pics[2] ) );
      }
    }
    return t.passed;
  }
};

}

static bool test_QpaHistoryAdmission()
{
  bool passed = EncGOPIfpAdmissionTest::testAdmissionOrder();
  passed = EncGOPIfpAdmissionTest::testReferences() && passed;
  passed = EncGOPIfpAdmissionTest::testHistoryScope() && passed;
  passed = EncGOPIfpAdmissionTest::testLegacyScope() && passed;
  passed = EncGOPIfpAdmissionTest::testProgressPredicates() && passed;
  passed = EncGOPIfpAdmissionTest::testPictureReset() && passed;
  passed = EncGOPIfpAdmissionTest::testActualWait( true ) && passed;
  passed = EncGOPIfpAdmissionTest::testActualWait( false ) && passed;
  using StageWait = EncGOPIfpAdmissionTest::StageWait;
  for( auto stageWait : { StageWait::BelowThresholdWork, StageWait::BelowThresholdOutput, StageWait::ThresholdWork, StageWait::FlushWork } )
    passed = EncGOPIfpAdmissionTest::testActualWait( true, stageWait ) && passed;
  return passed;
}

bool test_ThreadPool();   // test_ThreadPool.cpp

struct UnitTestEntry
{
  std::string name;
  bool ( *fn )();
};

static const UnitTestEntry test_suites[] = {
#if ENABLE_SIMD_OPT_QUANT
    { "DepQuant", test_DepQuant },
    { "Quant", test_Quant },
#endif
#if ENABLE_SIMD_OPT_INTRAPRED
    { "IntraPred", test_IntraPred },
#endif
#if ENABLE_SIMD_TRAFO
    { "TCoeffOps", test_TCoeffOps },
    { "TrQuant", test_TrQuant },
#endif
#if ENABLE_SIMD_OPT_MCTF
    { "MCTF", test_MCTF },
#endif
#if ENABLE_SIMD_OPT_BDOF
    { "InterPred", test_InterPred },
#endif
#if ENABLE_SIMD_OPT_DIST
    { "RdCost", test_RdCost },
#endif
#if ENABLE_SIMD_OPT_AFFINE_ME
    { "AffineGradientSearch", test_AffineGradientSearch },
#endif
#if ENABLE_SIMD_OPT_BUFFER
    { "PelBufferOps", test_PelBufferOps },
#endif
#if ENABLE_SIMD_OPT_MCIF
    { "InterpolationFilter", test_InterpolationFilter },
#endif
#if ENABLE_SIMD_OPT_ALF
    { "ALF", test_AdaptiveLoopFilter },
#endif
#if ENABLE_SIMD_OPT_SAO
    { "SAO", test_SampleAdaptiveOffset },
#endif
#if ENABLE_SIMD_DBLF
    { "LoopFilterPandQ", test_LoopFilterPandQ },
    { "LoopFilterPelLuma", test_LoopFilterPelLuma },
#endif
#if ENABLE_SIMD_OPT
    { "BvSearch", test_BvSearchOps },
#endif
#if ENABLE_SIMD_OPT_FGA
    { "FGAnalyzerKernels", test_FGAnalyzerKernels },
#endif
#if ENABLE_SIMD_OPT
    { "CuTree", test_CuTree },
#endif
    { "FGAnalyzerBrightLevels", test_FGAnalyzerBrightLevels },
    { "CuTreeRefs", test_CuTreeRefs },
    { "ThreadPool", test_ThreadPool },
    { "QpaHistoryPublication", test_QpaHistoryPublication },
    { "QpaHistoryAdmission", test_QpaHistoryAdmission },
    { "RefreshMarking", test_RefreshMarking },
    { "MultiSliceMap", test_MultiSliceMap },
};

struct UnitTestArgs
{
  bool isFast = false;
  bool show_help = false;
  int seed;
  std::string simd;
  std::string testcase;
};

static inline std::string get_testcase_help_text()
{
  std::ostringstream sstm;
  sstm << "Run a single test suite. One of: ";
  bool first = true;
  for( const auto& entry : test_suites )
  {
    if( !first )
    { 
      sstm << ", ";
    }
    first = false;
    sstm << entry.name;
  }
  return sstm.str();
}

UnitTestArgs parse_args( int argc, char* argv[] )
{
  UnitTestArgs args;
  args.seed = ( unsigned )time( NULL );

  po::Options opts;
  opts.addOptions()
    ( "help,h", args.show_help, "Show help", true )
    ( "seed", args.seed, "Set random seed for running tests" )
    ( "testcase,t", args.testcase, get_testcase_help_text(), false )
    ( "fast", args.isFast, "Run a fast but less real-world accurate version of the tests", false )
    ( "SIMD", args.simd, "Test a specific SIMD extension.", false );

  po::SilentReporter err;
  po::scanArgv( opts, argc, ( const char** )argv, err );

  g_fastUnitTest = args.isFast;

  if( args.show_help )
  {
    std::ostringstream help_sstm;
    po::doHelp( help_sstm, opts );
    std::cout << help_sstm.str() << "\n";
    exit( EXIT_SUCCESS );
  }

  return args;
}

int main( int argc, char* argv[] )
{
  UnitTestArgs args = parse_args( argc, argv );

  const char* simd = vvenc_set_SIMD_extension( args.simd.c_str() );
  if( !simd )
  {
    std::cout << args.simd << " is not supported!\n\n";
    exit( EXIT_FAILURE );
  }
  g_simdExtension = simd;

  srand( args.seed );
  std::cout << "Running unit tests with seed=" << args.seed << " SIMD=" << simd << ".\n\n";

  bool passed = true;

  for( const auto& entry : test_suites )
  {
    if( args.testcase == "" || args.testcase == entry.name )
    {
      std::cout << "Running test suite: " << entry.name << "\n";
      passed = entry.fn() && passed;
    }
  }

  if( !passed )
  {
    printf( "\nerror: some tests failed for seed=%u!\n\n", args.seed );
    exit( EXIT_FAILURE );
  }
  printf( "\nsuccess: all tests passed!\n\n" );
}
