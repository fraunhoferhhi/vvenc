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
/**
 * \file
 * \brief Implementation of quantization functions
 */
//#define USE_AVX2
// ====================================================================================================================
// Includes
// ====================================================================================================================

#pragma once

#include "CommonDefX86.h"
#include "Rom.h"
#include "QuantRDOQ2.h"

#if defined(TARGET_SIMD_X86)  && ENABLE_SIMD_OPT_QUANT

//! \ingroup CommonLib
//! \{

namespace vvenc {

#define cond_mm_prefetch(a,b) _mm_prefetch(a,b)
//#define cond_mm_prefetch(a,b)

static constexpr unsigned short levmask[16] = {0xffff,0xffff,0xffff,0xffff,0xffff,0xffff,0xffff,0xffff,0,0,0,0,0,0,0,0};

#ifdef USE_AVX2
// DeQuantCoreSIMD for rows of a multiple of 16 coefficients, 16 per step: the same arithmetic in 256-bit registers.
// The 32-bit products come from interleaving the 16-bit low and high product halves, which works per 128-bit lane, so
// each load is first reordered by 64-bit quarters (0, 2, 1, 3): the low interleave then gives coefficients 0-7 in
// order and the high one 8-15.
template<bool isLeftShift>
static void DeQuantRows16_AVX2( const int width, const int height, const int scale, const TCoeffSig* const piQCoef, const size_t piQCfStride,
                                TCoeff* const piCoef, const int shift, const int inputMaximum, const TCoeff transformMaximum )
{
  const __m256i vmax   = _mm256_set1_epi16( ( short ) inputMaximum );
  const __m256i vmin   = _mm256_set1_epi16( ( short ) ( -inputMaximum - 1 ) );
  const __m256i vTmax  = _mm256_set1_epi32( transformMaximum );
  const __m256i vTmin  = _mm256_set1_epi32( -transformMaximum - 1 );
  const __m256i vscale = _mm256_set1_epi16( ( short ) scale );
  const __m256i vadd   = _mm256_set1_epi32( isLeftShift ? 0 : 1 << ( shift - 1 ) );
  const __m128i vshift = _mm_cvtsi32_si128( shift );

  const auto scaleAndClip = [&]( __m256i v )
  {
    v = isLeftShift ? _mm256_sll_epi32( v, vshift ) : _mm256_sra_epi32( _mm256_add_epi32( v, vadd ), vshift );
    return _mm256_min_epi32( _mm256_max_epi32( v, vTmin ), vTmax );
  };

  for( int y = 0; y < height; y++ )
  {
    for( int x = 0; x < width; x += 16 )
    {
      __m256i level = _mm256_loadu_si256( ( const __m256i* ) &piQCoef[x + y * piQCfStride] );
      level = _mm256_permute4x64_epi64( level, 0 + ( 2 << 2 ) + ( 1 << 4 ) + ( 3 << 6 ) );
      level = _mm256_min_epi16( _mm256_max_epi16( level, vmin ), vmax );
      const __m256i productLow  = _mm256_mullo_epi16( level, vscale );
      const __m256i productHigh = _mm256_mulhi_epi16( level, vscale );
      _mm256_storeu_si256( ( __m256i* ) &piCoef[x + y * width],     scaleAndClip( _mm256_unpacklo_epi16( productLow, productHigh ) ) );
      _mm256_storeu_si256( ( __m256i* ) &piCoef[x + y * width + 8], scaleAndClip( _mm256_unpackhi_epi16( productLow, productHigh ) ) );
    }
  }
}
#endif

template<X86_VEXT vext>
static void DeQuantCoreSIMD(const int maxX,const int maxY,const int scale,const TCoeffSig *const piQCoef,const size_t piQCfStride,TCoeff *const piCoef,const int rightShift,const int inputMaximum,const TCoeff transformMaximum)
{
#ifdef USE_AVX2
  if( vext >= AVX2 && maxX >= 15 )
  {
    CHECKD( ( maxX + 1 ) % 16 != 0, "transform widths are powers of two: 16 or more is a multiple of 16" );
    if( rightShift > 0 )
      DeQuantRows16_AVX2<false>( maxX + 1, maxY + 1, scale, piQCoef, piQCfStride, piCoef, rightShift, inputMaximum, transformMaximum );
    else
      DeQuantRows16_AVX2<true>( maxX + 1, maxY + 1, scale, piQCoef, piQCfStride, piCoef, -rightShift, inputMaximum, transformMaximum );
    return;
  }
#endif
  // TODO: TCoeffSig!!!
  const int inputMinimum = -(inputMaximum+1);
  const TCoeff transformMinimum = -(transformMaximum+1);
  const int width = maxX+1;

  __m128i vlevmask;
  if (maxX<7)
    vlevmask = _mm_loadu_si128( ( __m128i const * )&levmask[7-maxX] );
  else
    vlevmask = _mm_set_epi64x(0xffffffffffffffff,0xffffffffffffffff);

  if (rightShift>0)
  {
    const Intermediate_Int iAdd = (Intermediate_Int) 1 << (rightShift - 1);

    __m128i v_max =  _mm_set1_epi16 ((short)inputMaximum);
    __m128i v_min =  _mm_set1_epi16 ((short)inputMinimum);
    __m128i v_Tmax =  _mm_set1_epi32 ((short)transformMaximum);
    __m128i v_Tmin =  _mm_set1_epi32 ((short)transformMinimum);
    __m128i v_scale = _mm_set1_epi16 ((short)scale);
    __m128i v_add = _mm_set1_epi32 (iAdd);
    __m128i v_rshift = _mm_set1_epi64x (rightShift);

    if (maxX<4)
    {
      for( int y = 0; y <= maxY; y++)
      {
        // maxX==0 (width 1) reads/writes exactly one coefficient: a plain
        // scalar load/store avoids the 6-byte input over-read and 12-byte
        // output over-write that _vv_loadl_epi64/_mm_storeu_si128 would
        // cause on a row that only owns 2/4 bytes.
        __m128i v_level = maxX == 0 ? _mm_set1_epi16( piQCoef[y * piQCfStride] )
                         : maxX == 1 ? _mm_set1_epi32( *( ( int const* ) & piQCoef[y * piQCfStride] ) )
                         : _vv_loadl_epi64( ( __m128i const* ) &piQCoef[y * piQCfStride] );
        v_level = _mm_and_si128(v_level,vlevmask);
        v_level = _mm_max_epi16 (v_level, v_min);
        v_level = _mm_min_epi16 (v_level, v_max);
        __m128i v_low = _mm_mullo_epi16(v_level,v_scale);
        __m128i v_high = _mm_mulhi_epi16(v_level,v_scale);

        v_level = _mm_unpacklo_epi16(v_low,v_high);
        v_level =  _mm_add_epi32(v_level,v_add);
        v_level = _mm_sra_epi32(v_level,v_rshift);

        v_level = _mm_max_epi32 (v_level, v_Tmin);
        v_level = _mm_min_epi32 (v_level, v_Tmax);
        if( maxX == 0 )
          piCoef[y * width] = _mm_cvtsi128_si32( v_level );
        else if( maxX == 1 )
          _vv_storel_epi64( (__m128i*)(piCoef + y * width), v_level );
        else
          _mm_storeu_si128( (__m128i*)(piCoef + y * width), v_level );
      }
    }
    else
    {
      for( int y = 0; y <= maxY; y++)
      {
        for( int x = 0; x <= maxX; x+=8)
        {
          __m128i v_level = _mm_loadu_si128( ( __m128i const* ) &piQCoef[x + y * piQCfStride] );
          v_level = _mm_and_si128(v_level,vlevmask);
          v_level = _mm_max_epi16 (v_level, v_min);
          v_level = _mm_min_epi16 (v_level, v_max);
          __m128i v_low = _mm_mullo_epi16(v_level,v_scale);
          __m128i v_high = _mm_mulhi_epi16(v_level,v_scale);

          v_level = _mm_unpacklo_epi16(v_low,v_high);
          v_level =  _mm_add_epi32(v_level,v_add);
          v_level = _mm_sra_epi32(v_level,v_rshift);

          v_level = _mm_max_epi32 (v_level, v_Tmin);
          v_level = _mm_min_epi32 (v_level, v_Tmax);
          _mm_storeu_si128(( __m128i * )(piCoef+x+y*width ), v_level );

          v_level = _mm_unpackhi_epi16(v_low,v_high);
          v_level =  _mm_add_epi32(v_level,v_add);
          v_level = _mm_sra_epi32(v_level,v_rshift);

          v_level = _mm_max_epi32 (v_level, v_Tmin);
          v_level = _mm_min_epi32 (v_level, v_Tmax);
          _mm_storeu_si128(( __m128i * )(piCoef+4+x+y*width ), v_level );
        }
      }
    }
  }
  else  // rightshift <0
  {
    __m128i v_max =  _mm_set1_epi16 ((short)inputMaximum);
    __m128i v_min =  _mm_set1_epi16 ((short)inputMinimum);
    __m128i v_Tmax =  _mm_set1_epi32 ((short)transformMaximum);
    __m128i v_Tmin =  _mm_set1_epi32 ((short)transformMinimum);
    __m128i v_scale = _mm_set1_epi16 ((short)scale);
    __m128i v_lshift = _mm_set1_epi64x (-rightShift);

    if (maxX<4)
    {
      for( int y = 0; y <= maxY; y++)
      {
        // See the rightShift>0 branch above for why maxX==0 needs its own
        // scalar load/store: the shared-with-maxX>=2 vector load/store
        // would over-read/over-write a row that only owns 2/4 bytes.
        __m128i v_level = maxX == 0 ? _mm_set1_epi16( piQCoef[y * piQCfStride] )
                         : maxX == 1 ? _mm_set1_epi32( *( ( int const* ) & piQCoef[y * piQCfStride] ) )
                         : _vv_loadl_epi64( ( __m128i const* ) &piQCoef[y * piQCfStride] );
        v_level = _mm_and_si128(v_level,vlevmask);

        v_level = _mm_max_epi16 (v_level, v_min);
        v_level = _mm_min_epi16 (v_level, v_max);
        __m128i v_low = _mm_mullo_epi16(v_level,v_scale);
        __m128i v_high = _mm_mulhi_epi16(v_level,v_scale);

        v_level = _mm_unpacklo_epi16(v_low,v_high);
        v_level = _mm_sll_epi32(v_level,v_lshift);

        v_level = _mm_max_epi32 (v_level, v_Tmin);
        v_level = _mm_min_epi32 (v_level, v_Tmax);

        if( maxX == 0 )
        {
          piCoef[y * width] = _mm_cvtsi128_si32( v_level );
        }
        else if( maxX == 1 )
        {
          _vv_storel_epi64( (__m128i*)(piCoef + y * width), v_level );
        }
        else
          _mm_storeu_si128(( __m128i * )(piCoef+y*width ), v_level );
      }
    }
    else
    {
      for( int y = 0; y <= maxY; y++)
      {
        for( int x = 0; x <= maxX; x+=8)
        {
          __m128i v_level = _mm_loadu_si128( ( __m128i const* ) &piQCoef[x + y * piQCfStride] );
          v_level = _mm_and_si128(v_level,vlevmask);
          v_level = _mm_max_epi16 (v_level, v_min);
          v_level = _mm_min_epi16 (v_level, v_max);
          __m128i v_low = _mm_mullo_epi16(v_level,v_scale);
          __m128i v_high = _mm_mulhi_epi16(v_level,v_scale);

          v_level = _mm_unpacklo_epi16(v_low,v_high);
          v_level = _mm_sll_epi32(v_level,v_lshift);

          v_level = _mm_max_epi32 (v_level, v_Tmin);
          v_level = _mm_min_epi32 (v_level, v_Tmax);
          _mm_storeu_si128(( __m128i * )(piCoef+x+y*width ), v_level );

          v_level = _mm_unpackhi_epi16(v_low,v_high);
          v_level = _mm_sll_epi32(v_level,v_lshift);

          v_level = _mm_max_epi32 (v_level, v_Tmin);
          v_level = _mm_min_epi32 (v_level, v_Tmax);
          _mm_storeu_si128(( __m128i * )(piCoef+4+x+y*width ), v_level );
        }
      }
    }
  }
}

template<X86_VEXT vext>
static void QuantCoreSIMD(const TransformUnit tu, const ComponentID compID, const CCoeffBuf& piCoef,CoeffSigBuf piQCoef,TCoeff &uiAbsSum, int &lastScanPos,TCoeff *deltaU,const int defaultQuantisationCoefficient,const int iQBits,const int64_t iAdd,const TCoeff entropyCodingMinimum,const TCoeff entropyCodingMaximum,const bool signHiding, const TCoeff m_thrVal)
{
  CoeffCodingContext cctx( tu, compID, signHiding );

  const CompArea &rect      = tu.blocks[compID];
  const uint32_t uiWidth    = rect.width;
  const uint32_t uiHeight   = rect.height;
  const uint32_t log2CGSize = cctx.log2CGSize();

  uiAbsSum = 0;

  const int iCGSize   = 1 << log2CGSize;

  const uint32_t lfnstIdx = tu.cu->lfnstIdx;
  const int iCGNum   = lfnstIdx > 0 ? 1 : std::min<int>(JVET_C0024_ZERO_OUT_TH, uiWidth) * std::min<int>(JVET_C0024_ZERO_OUT_TH, uiHeight) >> cctx.log2CGSize();
  int       iScanPos = ( iCGNum << log2CGSize ) - 1;

  if( lfnstIdx > 0 && ( ( uiWidth == 4 && uiHeight == 4 ) || ( uiWidth == 8 && uiHeight == 8 ) ) )
  {
    iScanPos = 7;
  }

  // Find first non-zero coeff
  for( ; iScanPos > 0; iScanPos-- )
  {
    uint32_t uiBlkPos = cctx.blockPos( iScanPos );
    if( piCoef.buf[uiBlkPos] )
      break;
  }

  //////////////////////////////////////////////////////////////////////////
  //  Loop over sub-sets (coefficient groups)
  //////////////////////////////////////////////////////////////////////////
  
  TCoeff thres = 0, useThres = 0;
  
  if( iQBits )
    thres = TCoeff( ( int64_t( m_thrVal ) << ( iQBits - 1 ) ) );
  else
    thres = TCoeff( ( int64_t( m_thrVal >> 1 ) << iQBits ) );

  useThres = thres / ( defaultQuantisationCoefficient << 2 );

  const bool is4x4sbb = log2CGSize == 4 && cctx.log2CGWidth() == 2;

  int subSetId = iScanPos >> log2CGSize;
  // if more than one 4x4 coding subblock is available, use SIMD to find first subblock with coefficient larger than threshold
  if( is4x4sbb && iScanPos >= 16 )
  {
    for( ; subSetId >= 1; subSetId-- )
    {
      // move the pointer to the beginning of the current subblock
      const int iScanPosinCG = iScanPos & ( iCGSize - 1 );
      const int firstTestPos = iScanPos - iScanPosinCG;
      uint32_t  uiBlkPos     = cctx.blockPos( firstTestPos );

      const __m128i xdfTh = _mm_set1_epi32( useThres );

      // read first line of the subblock and check for coefficients larger than the threshold
      // assumming the subblocks are dense 4x4 blocks in raster scan order with the stride of tuPars.m_width
      __m128i xl0 = _mm_abs_epi32( _mm_loadu_si128( ( const __m128i* ) &piCoef.buf[uiBlkPos] ) );
      __m128i xdf = _mm_cmpgt_epi32( xl0, xdfTh );

      // same for the next line in the subblock
      uiBlkPos += uiWidth;
      xl0 = _mm_abs_epi32( _mm_loadu_si128( ( const __m128i* ) &piCoef.buf[uiBlkPos] ) );
      xdf = _mm_or_si128( xdf, _mm_cmpgt_epi32( xl0, xdfTh ) );

      // and the third line
      uiBlkPos += uiWidth;
      xl0 = _mm_abs_epi32( _mm_loadu_si128( ( const __m128i* ) &piCoef.buf[uiBlkPos] ) );
      xdf = _mm_or_si128( xdf, _mm_cmpgt_epi32( xl0, xdfTh ) );

      // and the last line
      uiBlkPos += uiWidth;
      xl0 = _mm_abs_epi32( _mm_loadu_si128( ( const __m128i* ) &piCoef.buf[uiBlkPos] ) );
      xdf = _mm_or_si128( xdf, _mm_cmpgt_epi32( xl0, xdfTh ) );

      if( _mm_testz_si128( xdf, xdf ) )
      {
        iScanPos -= iScanPosinCG + 1;
        continue;
      }
      else
      {
        break;
      }
    }
  }

  const int qBits8 = iQBits - 8;
  piQCoef.memset( 0 );

  lastScanPos = iScanPos;

  if( is4x4sbb && ( iScanPos & 15 ) == 15 )
  {
#if defined( USE_AVX2 ) && 0 // sometimes has undefined behavior
    if( vext >= AVX2 )
    {
      const __m256i vNull   = _mm256_setzero_si256();
      const __m256i vQuantCoeff = _mm256_set1_epi32(defaultQuantisationCoefficient);
      const __m256i vAdd    = _mm256_set1_epi64x(iAdd);
      const __m256i vMax    = _mm256_set1_epi32(entropyCodingMaximum);
      const __m256i vMin    = _mm256_set1_epi32(entropyCodingMinimum);
      const __m256i vMask   = _mm256_set_epi32( 0, -1, 0, -1, 0, -1, 0, -1 );
      __m256i vAbsSum = vNull;

      for( subSetId = iScanPos >> log2CGSize; subSetId >= 0; subSetId-- )
      {
        int uiBlockPos = cctx.blockPos( subSetId << log2CGSize );

        for( int line = 0; line < 4; line += 2, uiBlockPos += ( 2 * uiWidth ) )
        {
          __m256i  vLevel = _mm256_castsi128_si256 (         _mm_loadu_si128((__m128i *)&piCoef.buf[uiBlockPos]           )    ); // coeff7,coeff6,coeff5,coeff4,coeff3,coeff2,coeff1,coeff0,
                   vLevel = _mm256_inserti128_si256( vLevel, _mm_loadu_si128((__m128i *)&piCoef.buf[uiBlockPos + uiWidth] ), 1 ); // coeff7,coeff6,coeff5,coeff4,coeff3,coeff2,coeff1,coeff0,
          __m256i vSign = _mm256_cmpgt_epi32 (vNull,vLevel);                            // sign3,sign2,sign1,sign0 FFFF or 0000
          vLevel = _mm256_abs_epi32 (vLevel);
          __m256i vdeltaU0 = _mm256_mul_epu32(vLevel,vQuantCoeff);                      // Tmp2,Tmp0
          __m256i  vdeltaU1 = _mm256_srli_si256(vLevel,4);                              // abs(0,vLevel3,vLevel2,vLevel1)
          vdeltaU1 = _mm256_mul_epu32(vdeltaU1,vQuantCoeff);                            // Tmp3,Tmp1
          __m256i vTmpLevel_0 = _mm256_add_epi64(vdeltaU0,vAdd);
          __m256i vTmpLevel_1 = _mm256_add_epi64(vdeltaU1,vAdd);
          const __m128i vQBits = _mm_cvtsi32_si128(iQBits)
          vTmpLevel_0 = _mm256_srl_epi64(vTmpLevel_0,vQBits);                          // Int32 Tmp2,Tmp0
          vTmpLevel_1 = _mm256_srl_epi64(vTmpLevel_1,vQBits);                          // Int32 Tmp3,Tmp1

          if (signHiding)
          {
            __m256i vBS0 = _mm256_sll_epi64(vTmpLevel_0,vQBits);
            __m256i vBS1 = _mm256_sll_epi64(vTmpLevel_1,vQBits);

            vdeltaU0 = _mm256_sub_epi64(vdeltaU0,vBS0);
            vdeltaU1 = _mm256_sub_epi64(vdeltaU1,vBS1);
            const __m128i vQBits8 = _mm_cvtsi32_si128(qBits8)
            vdeltaU0 = _mm256_srl_epi64(vdeltaU0,vQBits8);
            vdeltaU1 = _mm256_srl_epi64(vdeltaU1,vQBits8);
            vdeltaU0 = _mm256_and_si256(vdeltaU0,vMask);
            vdeltaU1 = _mm256_and_si256(vdeltaU1,vMask);
            vdeltaU1 = _mm256_slli_epi64(vdeltaU1,32);
            vdeltaU0 = _mm256_or_si256(vdeltaU0,vdeltaU1);
            _mm_storeu_si128( ( __m128i * )&deltaU[uiBlockPos],          _mm256_castsi256_si128  (vdeltaU0));
            _mm_storeu_si128( ( __m128i * )&deltaU[uiBlockPos + uiWidth],_mm256_extracti128_si256(vdeltaU0, 1));
          }
          __m256i vquantMag0 = _mm256_and_si256(vTmpLevel_0,vMask);
          __m256i vquantMag1 = _mm256_and_si256(vTmpLevel_1,vMask);
          vquantMag1  = _mm256_slli_epi64(vquantMag1,32);
          vTmpLevel_0 = _mm256_or_si256(vquantMag0,vquantMag1);
          vAbsSum     = _mm256_add_epi32(vAbsSum,vTmpLevel_0);
          vTmpLevel_1 = _mm256_and_si256(vTmpLevel_0,vSign);                            // mask only neg values
          vTmpLevel_0 = _mm256_andnot_si256(vSign,vTmpLevel_0);                         // mask only pos values
          vTmpLevel_0 = _mm256_sub_epi32(vTmpLevel_0,vTmpLevel_1);
          vTmpLevel_0 = _mm256_min_epi32(vMax, _mm256_max_epi32(vMin,vTmpLevel_0));     // clip to 16 Bit
          vTmpLevel_0 = _mm256_packs_epi32(vTmpLevel_0,vTmpLevel_0);
          _vv_storel_epi64( ( __m128i * )&piQCoef.buf[uiBlockPos],          _mm256_castsi256_si128  (vTmpLevel_0));
          _vv_storel_epi64( ( __m128i * )&piQCoef.buf[uiBlockPos + uiWidth],_mm256_extracti128_si256(vTmpLevel_0, 1));
        }
      }

      __m128i xAbsSum = _mm_add_epi32( _mm256_castsi256_si128( vAbsSum ), _mm256_extracti128_si256( vAbsSum, 1 ) );
      xAbsSum = _mm_hadd_epi32( xAbsSum, xAbsSum );
      xAbsSum = _mm_hadd_epi32( xAbsSum, xAbsSum );

      uiAbsSum += _mm_cvtsi128_si32( xAbsSum );
    }  //AVX2
    else
#endif
    {
      const __m128i vNull = _mm_setzero_si128();
      const __m128i vQuantCoeff = _mm_set1_epi32(defaultQuantisationCoefficient);
      const __m128i vAdd  = _mm_set1_epi64x(iAdd);
      const __m128i vMin  = _mm_set1_epi32(entropyCodingMinimum);
      const __m128i vMax  = _mm_set1_epi32(entropyCodingMaximum);
      const __m128i vMask = _mm_set_epi32(0, -1, 0, -1);
      __m128i vAbsSum = vNull;

      for( subSetId = iScanPos >> log2CGSize; subSetId >= 0; subSetId-- )
      {
        int uiBlockPos = cctx.blockPos( subSetId << log2CGSize );

        for( int line = 0; line < 4; line++, uiBlockPos += uiWidth )
        {
          __m128i vLevel = _mm_loadu_si128((__m128i*)&piCoef.buf[uiBlockPos]);      // coeff3,coeff2,coeff1,coeff0,
          __m128i vSign = _mm_cmpgt_epi32 (vNull,vLevel);                           // sign3,sign2,sign1,sign0 FFFF or 0000
          vLevel = _mm_abs_epi32 (vLevel);                                          // abs(vLevel3,vLevel2,vLevel1,vLevel0)
          __m128i vdeltaU0 = _mm_mul_epu32(vLevel,vQuantCoeff);                     // Tmp2,Tmp0
          __m128i vdeltaU1 = _mm_srli_si128(vLevel,4);                             // abs(0,vLevel3,vLevel2,vLevel1)
          vdeltaU1 = _mm_mul_epu32(vdeltaU1,vQuantCoeff);                           // Tmp3,Tmp1
          __m128i vTmpLevel_0 = _mm_add_epi64(vdeltaU0,vAdd);
          __m128i vTmpLevel_1 = _mm_add_epi64(vdeltaU1,vAdd);
          const __m128i vQBits = _mm_cvtsi32_si128(iQBits);
          vTmpLevel_0 = _mm_srl_epi64(vTmpLevel_0,vQBits);                         // Int32 Tmp2,Tmp0
          vTmpLevel_1 = _mm_srl_epi64(vTmpLevel_1,vQBits);                         // Int32 Tmp3,Tmp1
          if (signHiding)
          {
            __m128i vBS0 = _mm_sll_epi64(vTmpLevel_0,vQBits);
            __m128i vBS1 = _mm_sll_epi64(vTmpLevel_1,vQBits);
            vdeltaU0 = _mm_sub_epi64(vdeltaU0,vBS0);
            vdeltaU1 = _mm_sub_epi64(vdeltaU1,vBS1);
            const __m128i vQBits8 = _mm_cvtsi32_si128(qBits8);
            vdeltaU0 = _mm_srl_epi64(vdeltaU0,vQBits8);
            vdeltaU1 = _mm_srl_epi64(vdeltaU1,vQBits8);
            vdeltaU0 = _mm_and_si128(vdeltaU0,vMask);
            vdeltaU1 = _mm_and_si128(vdeltaU1,vMask);
            vdeltaU1 = _mm_slli_epi64(vdeltaU1,32);
            vdeltaU0 = _mm_or_si128(vdeltaU0,vdeltaU1);
           _mm_storeu_si128( ( __m128i * ) &deltaU[uiBlockPos],vdeltaU0);
          }
          __m128i vquantMag0 =  _mm_and_si128(vTmpLevel_0,vMask);
          __m128i vquantMag1 =  _mm_and_si128(vTmpLevel_1,vMask);
          vquantMag1  = _mm_slli_epi64(vquantMag1,32);
          vTmpLevel_0 = _mm_or_si128(vquantMag0,vquantMag1);
          vAbsSum     = _mm_add_epi32(vAbsSum,vTmpLevel_0);
          vTmpLevel_1 = _mm_and_si128(vTmpLevel_0,vSign);                           // mask only neg values
          vTmpLevel_0 = _mm_andnot_si128(vSign,vTmpLevel_0);                        // mask only pos values
          vTmpLevel_0 = _mm_sub_epi32(vTmpLevel_0,vTmpLevel_1);
          vTmpLevel_0 = _mm_min_epi32(vMax, _mm_max_epi32(vMin,vTmpLevel_0));       // clip to 16 Bit
          vTmpLevel_0 = _mm_packs_epi32(vTmpLevel_0,vTmpLevel_0);
          _vv_storel_epi64( ( __m128i * ) &piQCoef.buf[uiBlockPos],vTmpLevel_0);
        }
      }

      vAbsSum = _mm_hadd_epi32( vAbsSum, vAbsSum );
      vAbsSum = _mm_hadd_epi32( vAbsSum, vAbsSum );

      uiAbsSum += _mm_cvtsi128_si32( vAbsSum );
    }
  }
  else
  {
    for( int currPos = 0; currPos <= iScanPos; currPos++ )
    {
      const int uiBlockPos  = cctx.blockPos( currPos );
      const TCoeff iLevel   = piCoef.buf[uiBlockPos];
      const TCoeff iSign    = (iLevel < 0 ? -1: 1);
      const int64_t  tmpLevel = (int64_t)abs(iLevel) * defaultQuantisationCoefficient;
      const TCoeff quantisedMagnitude = TCoeff((tmpLevel + iAdd ) >> iQBits);
      if (signHiding)
      {
        deltaU[uiBlockPos] = (TCoeff)((tmpLevel - ((int64_t)quantisedMagnitude<<iQBits) )>> qBits8);
      }
      uiAbsSum += quantisedMagnitude;
      const TCoeff quantisedCoefficient = quantisedMagnitude * iSign;
      piQCoef.buf[uiBlockPos] = Clip3<TCoeff>( entropyCodingMinimum, entropyCodingMaximum, quantisedCoefficient );
    } // for n
  }
}

template<X86_VEXT vext>
static bool NeedRdoqSIMD( const TCoeff* pCoeff, size_t numCoeff, int quantCoeff, int64_t offset, int shift )
{
  const __m128i vshift = _mm_cvtsi32_si128( shift );
#if USE_AVX2
  if( vext >= AVX2 && ( numCoeff & 15 ) == 0 )
  {
    __m256i xqnt = _mm256_set1_epi32( quantCoeff );
    __m256i xoff = _mm256_set1_epi64x( offset );

    for( int uiBlockPos = 0; uiBlockPos < numCoeff; uiBlockPos += 16 )
    {
      __m256i xcff  = _mm256_loadu_si256( ( const __m256i* ) &pCoeff[uiBlockPos] );
              xcff  = _mm256_abs_epi32( xcff );

      __m256i xlvl1 = _mm256_mul_epi32( xcff, xqnt );
              xcff  = _mm256_shuffle_epi32( xcff, 1 + ( 3 << 4 ) );
      __m256i xlvl2 = _mm256_mul_epi32( xcff, xqnt );
              xlvl1 = _mm256_add_epi64( xlvl1, xoff );
              xlvl2 = _mm256_add_epi64( xlvl2, xoff );
              xlvl1 = _mm256_srl_epi64( xlvl1, vshift );
              xlvl2 = _mm256_srl_epi64( xlvl2, vshift );

      __m256i xany  = _mm256_or_si256( xlvl1, xlvl2 );
      
              xcff  = _mm256_loadu_si256( ( const __m256i* ) &pCoeff[uiBlockPos + 8] );
              xcff  = _mm256_abs_epi32( xcff );
              
              xlvl1 = _mm256_mul_epi32( xcff, xqnt );
              xcff  = _mm256_shuffle_epi32( xcff, 1 + ( 3 << 4 ) );
              xlvl2 = _mm256_mul_epi32( xcff, xqnt );
              xlvl1 = _mm256_add_epi64( xlvl1, xoff );
              xlvl2 = _mm256_add_epi64( xlvl2, xoff );
              xlvl1 = _mm256_srl_epi64( xlvl1, vshift );
              xlvl2 = _mm256_srl_epi64( xlvl2, vshift );

              xany  = _mm256_or_si256( xany, _mm256_or_si256( xlvl1, xlvl2 ) );

      if( !_mm256_testz_si256( xany, xany ) )
      {
        return true;
      }
    }
    return false;
  }
  else if( vext >= AVX2 && ( numCoeff & 7 ) == 0 )
  {
    __m256i xqnt = _mm256_set1_epi32( quantCoeff );
    __m256i xoff = _mm256_set1_epi64x( offset );

    for( int uiBlockPos = 0; uiBlockPos < numCoeff; uiBlockPos += 8 )
    {
      __m256i xcff  = _mm256_loadu_si256( ( const __m256i* ) &pCoeff[uiBlockPos] );
              xcff  = _mm256_abs_epi32( xcff );

      __m256i xlvl1 = _mm256_mul_epi32( xcff, xqnt );
              xcff  = _mm256_shuffle_epi32( xcff, 1 + ( 3 << 4 ) );
      __m256i xlvl2 = _mm256_mul_epi32( xcff, xqnt );
              xlvl1 = _mm256_add_epi64( xlvl1, xoff );
              xlvl2 = _mm256_add_epi64( xlvl2, xoff );
              xlvl1 = _mm256_srl_epi64( xlvl1, vshift );
              xlvl2 = _mm256_srl_epi64( xlvl2, vshift );

      __m256i xany  = _mm256_or_si256( xlvl1, xlvl2 );

      if( !_mm256_testz_si256( xany, xany ) )
      {
        return true;
      }
    }
    return false;
  }
  else
#endif
  if( ( numCoeff & 3 ) == 0 )
  {
    __m128i xqnt = _mm_set1_epi32( quantCoeff );
    __m128i xoff = _mm_set1_epi64x( offset );

    for( int uiBlockPos = 0; uiBlockPos < numCoeff; uiBlockPos += 4 )
    {
      __m128i xcff  = _mm_loadu_si128( ( const __m128i* ) &pCoeff[uiBlockPos] );
              xcff  = _mm_abs_epi32( xcff );

      __m128i xlvl1 = _mm_mul_epi32( xcff, xqnt );
              xcff  = _mm_shuffle_epi32( xcff, 1 + ( 3 << 4 ) );
      __m128i xlvl2 = _mm_mul_epi32( xcff, xqnt );
              xlvl1 = _mm_add_epi64( xlvl1, xoff );
              xlvl2 = _mm_add_epi64( xlvl2, xoff );
              xlvl1 = _mm_srl_epi64( xlvl1, vshift );
              xlvl2 = _mm_srl_epi64( xlvl2, vshift );

      __m128i xany  = _mm_or_si128( xlvl1, xlvl2 );

      if( !_mm_test_all_zeros( xany, xany ) )
      {
        return true;
      }
    }
    return false;
  }
  else
  {
    for( int uiBlockPos = 0; uiBlockPos < numCoeff; uiBlockPos++ )
    {
      const TCoeff   iLevel = pCoeff[uiBlockPos];
      const int64_t  tmpLevel = ( int64_t ) std::abs( iLevel ) * quantCoeff;
      const TCoeff quantisedMagnitude = TCoeff( ( tmpLevel + offset ) >> shift );

      if( quantisedMagnitude != 0 )
      {
        return true;
      }
    } // for n
    return false;
  }
}

// ---------------------------------------------------------------------------------------------------------------------
// BDPCM residuals (Quant::xFwdResDPCM / xInvResDPCMVer) for blocks a multiple of 4 wide. The forward residual is a
// 16-bit wrap-around subtraction, the vertical inverse a 16-bit saturating addition: both equal the C versions.
// ---------------------------------------------------------------------------------------------------------------------

template<X86_VEXT vext>
static void fwdResDPCM_SIMD( TCoeffSig* coef, const ptrdiff_t stride, const int width, const int height, const bool vertical )
{
  if( width & 3 )
  {
    Quant::fwdResDPCMCore( coef, stride, width, height, vertical );
    return;
  }

  if( !vertical && width == 4 )
  {
    // two rows per vector: the 64-bit shift moves each row by one coefficient and shifts in a zero
    int y = 0;
    for( ; y + 2 <= height; y += 2, coef += 2 * stride )
    {
      const __m128i cur  = _mm_unpacklo_epi64( _vv_loadl_epi64( ( const __m128i* ) coef ), _vv_loadl_epi64( ( const __m128i* ) &coef[stride] ) );
      const __m128i diff = _mm_sub_epi16( cur, _mm_slli_epi64( cur, 16 ) );
      _vv_storel_epi64( ( __m128i* ) coef, diff );
      _vv_storel_epi64( ( __m128i* ) &coef[stride], _mm_unpackhi_epi64( diff, diff ) );
    }
    if( y < height )
    {
      const __m128i cur = _vv_loadl_epi64( ( const __m128i* ) coef );
      _vv_storel_epi64( ( __m128i* ) coef, _mm_sub_epi16( cur, _mm_slli_epi64( cur, 16 ) ) );
    }
  }
  else if( !vertical )
  {
    for( int y = 0; y < height; y++, coef += stride )
    {
      // from the right, so that each left neighbour is still the original value when it is read
      int x = width - 8;
      for( ; x > 0; x -= 8 )
      {
        const __m128i cur  = _mm_loadu_si128( ( const __m128i* ) &coef[x] );
        const __m128i left = _mm_loadu_si128( ( const __m128i* ) &coef[x - 1] );
        _mm_storeu_si128( ( __m128i* ) &coef[x], _mm_sub_epi16( cur, left ) );
      }
      // the first 8 or 4 coefficients: the first one has no left neighbour and stays
      if( x == 0 )
      {
        const __m128i cur = _mm_loadu_si128( ( const __m128i* ) coef );
        _mm_storeu_si128( ( __m128i* ) coef, _mm_sub_epi16( cur, _mm_slli_si128( cur, 2 ) ) );
      }
      else
      {
        const __m128i cur = _vv_loadl_epi64( ( const __m128i* ) coef );
        _vv_storel_epi64( ( __m128i* ) coef, _mm_sub_epi16( cur, _mm_slli_si128( cur, 2 ) ) );
      }
    }
  }
  else
  {
    // from the bottom, so that each upper neighbour is still the original value when it is read
    coef += stride * ( height - 1 );
    for( int y = height - 1; y > 0; y--, coef -= stride )
    {
      int x = 0;
      for( ; x + 8 <= width; x += 8 )
      {
        const __m128i cur = _mm_loadu_si128( ( const __m128i* ) &coef[x] );
        const __m128i up  = _mm_loadu_si128( ( const __m128i* ) &coef[x - stride] );
        _mm_storeu_si128( ( __m128i* ) &coef[x], _mm_sub_epi16( cur, up ) );
      }
      if( x < width )
      {
        const __m128i cur = _vv_loadl_epi64( ( const __m128i* ) &coef[x] );
        const __m128i up  = _vv_loadl_epi64( ( const __m128i* ) &coef[x - stride] );
        _vv_storel_epi64( ( __m128i* ) &coef[x], _mm_sub_epi16( cur, up ) );
      }
    }
  }
}

template<X86_VEXT vext>
static void invResDPCMVer_SIMD( const TCoeffSig* coef, const ptrdiff_t coefStride, TCoeffSig* dst, const ptrdiff_t dstStride, const int width, const int height )
{
  if( width & 3 )
  {
    Quant::invResDPCMVerCore( coef, coefStride, dst, dstStride, width, height );
    return;
  }

  std::copy( coef, coef + width, dst );
  for( int y = 1; y < height; y++ )
  {
    coef += coefStride;
    dst  += dstStride;
    int x = 0;
    for( ; x + 8 <= width; x += 8 )
    {
      const __m128i sum = _mm_adds_epi16( _mm_loadu_si128( ( const __m128i* ) &dst[x - dstStride] ), _mm_loadu_si128( ( const __m128i* ) &coef[x] ) );
      _mm_storeu_si128( ( __m128i* ) &dst[x], sum );
    }
    if( x < width )
    {
      const __m128i sum = _mm_adds_epi16( _vv_loadl_epi64( ( const __m128i* ) &dst[x - dstStride] ), _vv_loadl_epi64( ( const __m128i* ) &coef[x] ) );
      _vv_storel_epi64( ( __m128i* ) &dst[x], sum );
    }
  }
}

// for each position in the coefficient scan of a 4x4 sub-block, the raster position it holds (row x 4 + column)
static const uint8_t g_sbbScanToRasterPos[16] = { 0, 4, 1, 8, 5, 2, 12, 9, 6, 3, 13, 10, 7, 14, 11, 15 };

// Quant::xFindFirstPos (moved from DepQuant, which keeps using it)
template<X86_VEXT vext>
static void findFirstPosSIMD( int& firstTestPos, const TCoeff* tCoeff, const ScanElement* scan, int width, int log2SbbWidth, int log2SbbHeight,
                   int defaultTh, bool zeroOutForThres, int zeroOutWidth, int zeroOutHeight )
{
  if( firstTestPos >= 15 && log2SbbWidth == 2 && log2SbbHeight == 2 )
  {
    CHECKD( ( firstTestPos & 15 ) != 15, "xFindFirstPos with 4x4 sub-blocks must start at a sub-block's last position" );
    const int sbbSize = 16;
    // move the pointer to the beginning of the current subblock
    firstTestPos -= ( sbbSize - 1 );

    const __m128i xdfTh = _mm_set1_epi32( defaultTh );
    const __m128i scanToRaster = _mm_loadu_si128( ( const __m128i* ) g_sbbScanToRasterPos );
#if _DEBUG
    for( int i = 0; i < sbbSize; i++ )
    {
      const int base = scan[firstTestPos].idx;
      CHECKD( scan[firstTestPos + i].idx != base + ( g_sbbScanToRasterPos[i] >> 2 ) * width + ( g_sbbScanToRasterPos[i] & 3 ), "not the scan of a subblock" );
    }
#endif

    // for each subblock
    for( ; firstTestPos >= 0; firstTestPos -= sbbSize )
    {
      // skip zeroed out blocks
      // for 64-point transformation the coding order takes care of that
      if( zeroOutForThres && ( scan[firstTestPos].x >= zeroOutWidth || scan[firstTestPos].y >= zeroOutHeight ) )
      {
        continue;
      }

      // check each line of the subblock for coefficients larger than the threshold
      // assumming the subblocks are dense 4x4 blocks in raster scan order with the stride of width
      int pos = scan[firstTestPos].idx;
      const __m128i xdf0 = _mm_cmpgt_epi32( _mm_abs_epi32( _mm_loadu_si128( ( const __m128i* ) & tCoeff[pos] ) ), xdfTh );
      pos += width;
      const __m128i xdf1 = _mm_cmpgt_epi32( _mm_abs_epi32( _mm_loadu_si128( ( const __m128i* ) & tCoeff[pos] ) ), xdfTh );
      pos += width;
      const __m128i xdf2 = _mm_cmpgt_epi32( _mm_abs_epi32( _mm_loadu_si128( ( const __m128i* ) & tCoeff[pos] ) ), xdfTh );
      pos += width;
      const __m128i xdf3 = _mm_cmpgt_epi32( _mm_abs_epi32( _mm_loadu_si128( ( const __m128i* ) & tCoeff[pos] ) ), xdfTh );

      // one bit per coefficient, in scan order: the highest one set is the position wanted, with no loop over the subblock
      const __m128i xdf  = _mm_packs_epi16( _mm_packs_epi32( xdf0, xdf1 ), _mm_packs_epi32( xdf2, xdf3 ) );
      const int     mask = _mm_movemask_epi8( _mm_shuffle_epi8( xdf, scanToRaster ) );
      if( mask )
      {
        firstTestPos += Log2( mask );
        return;
      }
    }
    return;
  }

  for( ; firstTestPos >= 0; firstTestPos-- )
  {
    if( zeroOutForThres && ( scan[firstTestPos].x >= zeroOutWidth ||
                            scan[firstTestPos].y >= zeroOutHeight ) )
    {
      continue;
    }
    if( abs( tCoeff[scan[firstTestPos].idx] ) > defaultTh )
    {
      break;
    }
  }
}


// Quant::xAllZeroLevels4x4: one compare of the 16 products against zeroLimit - 1
template<X86_VEXT vext>
static bool allZeroLevels4x4SIMD( const TCoeff* src, ptrdiff_t stride, int quantScale, int zeroLimit )
{
  const __m128i vQs  = _mm_set1_epi32( quantScale );
  const __m128i vLim = _mm_set1_epi32( zeroLimit - 1 );
  __m128i       vAny = _mm_setzero_si128();
  for( int r = 0; r < 4; r++, src += stride )
  {
    vAny = _mm_or_si128( vAny, _mm_cmpgt_epi32( _mm_mullo_epi32( _mm_abs_epi32( _mm_loadu_si128( ( const __m128i* ) src ) ), vQs ), vLim ) );
  }
  return _mm_testz_si128( vAny, vAny );
}

// ---------------------------------------------------------------------------------------------------------------------
// Scaling lists: every coefficient has its own (de)quantization scale (Quant.h, xDeQuantScaled, xQuantScaled,
// xNeedRdoqScaled)
// ---------------------------------------------------------------------------------------------------------------------

// Dequantization of 4 / 8 levels. The levels are clipped in 16 bits and widened to 32 (sign in the high half); a scale
// fits 15 bits (zero high half), so madd_epi16 of the two gives their exact 32-bit product in one instruction.
template<bool isLeftShift>
static inline __m128i deQuantScaled4_SSE( __m128i level16, const int* dequantCoef, __m128i inMin, __m128i inMax, __m128i add,
                                          __m128i shift, __m128i outMin, __m128i outMax )
{
  level16   = _mm_min_epi16( _mm_max_epi16( level16, inMin ), inMax );
  __m128i v = _mm_madd_epi16( _mm_cvtepi16_epi32( level16 ), _mm_loadu_si128( ( const __m128i* ) dequantCoef ) );
  v         = isLeftShift ? _mm_sll_epi32( v, shift ) : _mm_sra_epi32( _mm_add_epi32( v, add ), shift );
  return _mm_min_epi32( _mm_max_epi32( v, outMin ), outMax );
}

template<X86_VEXT vext, bool isLeftShift>
static void deQuantScaledRows( const TCoeffSig* level, const int* dequantCoef, TCoeff* coef, int numCoeff, int shift,
                               int inputMaximum, TCoeff transformMaximum )
{
  const __m128i inMin  = _mm_set1_epi16( short( -inputMaximum - 1 ) );
  const __m128i inMax  = _mm_set1_epi16( short( inputMaximum ) );
  const __m128i vshift = _mm_cvtsi32_si128( shift );
  const int     add    = isLeftShift ? 0 : 1 << ( shift - 1 );
  int n = 0;
#ifdef USE_AVX2
  if( vext >= AVX2 )
  {
    const __m256i vadd   = _mm256_set1_epi32( add );
    const __m256i outMin = _mm256_set1_epi32( -transformMaximum - 1 );
    const __m256i outMax = _mm256_set1_epi32( transformMaximum );
    for( ; n + 8 <= numCoeff; n += 8 )
    {
      const __m128i level16 = _mm_min_epi16( _mm_max_epi16( _mm_loadu_si128( ( const __m128i* ) &level[n] ), inMin ), inMax );
      __m256i v = _mm256_madd_epi16( _mm256_cvtepi16_epi32( level16 ), _mm256_loadu_si256( ( const __m256i* ) &dequantCoef[n] ) );
      v         = isLeftShift ? _mm256_sll_epi32( v, vshift ) : _mm256_sra_epi32( _mm256_add_epi32( v, vadd ), vshift );
      _mm256_storeu_si256( ( __m256i* ) &coef[n], _mm256_min_epi32( _mm256_max_epi32( v, outMin ), outMax ) );
    }
  }
#endif
  const __m128i vadd   = _mm_set1_epi32( add );
  const __m128i outMin = _mm_set1_epi32( -transformMaximum - 1 );
  const __m128i outMax = _mm_set1_epi32( transformMaximum );
  for( ; n < numCoeff; n += 4 )
  {
    const __m128i level16 = _vv_loadl_epi64( ( const __m128i* ) &level[n] );
    _mm_storeu_si128( ( __m128i* ) &coef[n], deQuantScaled4_SSE<isLeftShift>( level16, &dequantCoef[n], inMin, inMax, vadd, vshift, outMin, outMax ) );
  }
}

template<X86_VEXT vext>
static void deQuantScaledSIMD( const TCoeffSig* level, const int* dequantCoef, TCoeff* coef, int numCoeff, int rightShift,
                               int inputMaximum, TCoeff transformMaximum )
{
  CHECKD( numCoeff % 4 != 0, "blocks have 4, 8, 16 ... coefficients" );
  if( rightShift > 0 )
    deQuantScaledRows<vext, false>( level, dequantCoef, coef, numCoeff, rightShift, inputMaximum, transformMaximum );
  else
    deQuantScaledRows<vext, true>( level, dequantCoef, coef, numCoeff, -rightShift, inputMaximum, transformMaximum );
}

// The magnitudes ( |coef| x quantCoef + add ) >> qBits of 4 coefficients, each the low 32 bits of the 64-bit value as the
// C code's TCoeff. mul_epi32 multiplies the even 32-bit lanes into 64 bits, so the odd lanes are shifted down for a second
// one; scaledEven / scaledOdd keep those products for the remainders. The sums are not negative, so the logical
// shift is exact.
static inline __m128i quantMagnitudes4_SSE( __m128i absCoef, __m128i quantCoef, __m128i add, __m128i qBits, __m128i& scaledEven, __m128i& scaledOdd )
{
  scaledEven = _mm_mul_epi32( absCoef, quantCoef );
  scaledOdd  = _mm_mul_epi32( _mm_srli_epi64( absCoef, 32 ), _mm_srli_epi64( quantCoef, 32 ) );
  const __m128i even = _mm_srl_epi64( _mm_add_epi64( scaledEven, add ), qBits );
  const __m128i odd  = _mm_srl_epi64( _mm_add_epi64( scaledOdd, add ), qBits );
  return _mm_blend_epi16( even, _mm_slli_epi64( odd, 32 ), 0xCC );   // the odd results into the odd 32-bit lanes
}

static inline TCoeff sumOfLanes_epi32( __m128i v )
{
  v = _mm_add_epi32( v, _mm_shuffle_epi32( v, 0x4E ) );
  v = _mm_add_epi32( v, _mm_shuffle_epi32( v, 0xB1 ) );
  return _mm_cvtsi128_si32( v );
}

#ifdef USE_AVX2
static inline __m256i quantMagnitudes8_AVX2( __m256i absCoef, __m256i quantCoef, __m256i add, __m128i qBits, __m256i& scaledEven, __m256i& scaledOdd )
{
  scaledEven = _mm256_mul_epi32( absCoef, quantCoef );
  scaledOdd  = _mm256_mul_epi32( _mm256_srli_epi64( absCoef, 32 ), _mm256_srli_epi64( quantCoef, 32 ) );
  const __m256i even = _mm256_srl_epi64( _mm256_add_epi64( scaledEven, add ), qBits );
  const __m256i odd  = _mm256_srl_epi64( _mm256_add_epi64( scaledOdd, add ), qBits );
  return _mm256_blend_epi32( even, _mm256_slli_epi64( odd, 32 ), 0xAA );
}
#endif

// Quant::xNeedRdoqScaled. As NeedRdoqSIMD, it stops at the first group of coefficients with a level: that is mostly the
// first one (the low frequencies come first), where a full pass would cost up to 1024 coefficients.
template<X86_VEXT vext>
static bool needRdoqScaledSIMD( const TCoeff* coef, const int* quantCoef, int numCoeff, int64_t add, int qBits )
{
  CHECKD( numCoeff % 4 != 0, "blocks have 4, 8, 16 ... coefficients" );
  const __m128i vqBits = _mm_cvtsi32_si128( qBits );
  int n = 0;
#ifdef USE_AVX2
  if( vext >= AVX2 )
  {
    const __m256i vadd = _mm256_set1_epi64x( add );
    __m256i scaledEven, scaledOdd;
    for( ; n + 16 <= numCoeff; n += 16 )
    {
      const __m256i mag0 = quantMagnitudes8_AVX2( _mm256_abs_epi32( _mm256_loadu_si256( ( const __m256i* ) &coef[n] ) ),
                                                  _mm256_loadu_si256( ( const __m256i* ) &quantCoef[n] ), vadd, vqBits, scaledEven, scaledOdd );
      const __m256i mag1 = quantMagnitudes8_AVX2( _mm256_abs_epi32( _mm256_loadu_si256( ( const __m256i* ) &coef[n + 8] ) ),
                                                  _mm256_loadu_si256( ( const __m256i* ) &quantCoef[n + 8] ), vadd, vqBits, scaledEven, scaledOdd );
      const __m256i any  = _mm256_or_si256( mag0, mag1 );
      if( !_mm256_testz_si256( any, any ) )
      {
        return true;
      }
    }
  }
#endif
  const __m128i vadd = _mm_set1_epi64x( add );
  __m128i scaledEven, scaledOdd;
  for( ; n < numCoeff; n += 4 )
  {
    const __m128i mag = quantMagnitudes4_SSE( _mm_abs_epi32( _mm_loadu_si128( ( const __m128i* ) &coef[n] ) ),
                                              _mm_loadu_si128( ( const __m128i* ) &quantCoef[n] ), vadd, vqBits, scaledEven, scaledOdd );
    if( !_mm_testz_si128( mag, mag ) )
    {
      return true;
    }
  }
  return false;
}

// Quant::xQuantScaled. Per coefficient: the magnitude (quantMagnitudes), the remainder ( scaled - magnitude << qBits )
// >> ( qBits - 8 ), the signed level clipped and packed to 16 bits. The remainder is negative where the rounding raised
// the magnitude; a logical 64-bit shift differs from the C code's arithmetic one only in its top qBits - 8 bits, so
// the low 32 bits stored agree (qBits - 8 <= 32).
template<X86_VEXT vext>
static TCoeff quantScaledSIMD( const TCoeff* coef, const int* quantCoef, ptrdiff_t stride, int width, int height, int qBits,
                               int64_t add, TCoeff entropyCodingMaximum, TCoeffSig* level, TCoeff* deltaU )
{
  if( width == stride )   // rows without gaps: one long row
  {
    width *= height;
    height = 1;
  }
  CHECKD( width % 4 != 0, "rows of 4, 8, 16 ... coefficients" );
  CHECKD( entropyCodingMaximum > 32767, "levels fit 16 bits" );
  CHECKD( qBits - 8 > 32, "the remainders' low 32 bits depend on the shift's kind" );
  const __m128i vqBits   = _mm_cvtsi32_si128( qBits );
  const __m128i vqBits8  = _mm_cvtsi32_si128( qBits - 8 );
  const __m128i vadd     = _mm_set1_epi64x( add );
  const __m128i levelMin = _mm_set1_epi32( -entropyCodingMaximum - 1 );
  const __m128i levelMax = _mm_set1_epi32( entropyCodingMaximum );
  __m128i       absSum   = _mm_setzero_si128();
#ifdef USE_AVX2
  const __m256i vadd256     = _mm256_set1_epi64x( add );
  const __m256i levelMin256 = _mm256_set1_epi32( -entropyCodingMaximum - 1 );
  const __m256i levelMax256 = _mm256_set1_epi32( entropyCodingMaximum );
  __m256i       absSum256   = _mm256_setzero_si256();
#endif
  for( int y = 0; y < height; y++, coef += stride, quantCoef += stride, level += stride, deltaU += stride )
  {
    int x = 0;
#ifdef USE_AVX2
    if( vext >= AVX2 )
    {
      for( ; x + 8 <= width; x += 8 )
      {
        const __m256i c = _mm256_loadu_si256( ( const __m256i* ) &coef[x] );
        __m256i scaledEven, scaledOdd;
        const __m256i mag = quantMagnitudes8_AVX2( _mm256_abs_epi32( c ), _mm256_loadu_si256( ( const __m256i* ) &quantCoef[x] ), vadd256, vqBits, scaledEven, scaledOdd );
        absSum256 = _mm256_add_epi32( absSum256, mag );

        const __m256i magEven = _mm256_and_si256( mag, _mm256_set1_epi64x( 0xffffffff ) );
        const __m256i magOdd  = _mm256_srli_epi64( mag, 32 );
        const __m256i remEven = _mm256_srl_epi64( _mm256_sub_epi64( scaledEven, _mm256_sll_epi64( magEven, vqBits ) ), vqBits8 );
        const __m256i remOdd  = _mm256_srl_epi64( _mm256_sub_epi64( scaledOdd, _mm256_sll_epi64( magOdd, vqBits ) ), vqBits8 );
        _mm256_storeu_si256( ( __m256i* ) &deltaU[x], _mm256_blend_epi32( remEven, _mm256_slli_epi64( remOdd, 32 ), 0xAA ) );

        const __m256i negative = _mm256_srai_epi32( c, 31 );   // -magnitude where coef < 0: ( mag ^ -1 ) + 1
        __m256i lev = _mm256_sub_epi32( _mm256_xor_si256( mag, negative ), negative );
        lev         = _mm256_min_epi32( _mm256_max_epi32( lev, levelMin256 ), levelMax256 );
        _mm_storeu_si128( ( __m128i* ) &level[x], _mm_packs_epi32( _mm256_castsi256_si128( lev ), _mm256_extracti128_si256( lev, 1 ) ) );
      }
    }
#endif
    for( ; x < width; x += 4 )
    {
      const __m128i c = _mm_loadu_si128( ( const __m128i* ) &coef[x] );
      __m128i scaledEven, scaledOdd;
      const __m128i mag = quantMagnitudes4_SSE( _mm_abs_epi32( c ), _mm_loadu_si128( ( const __m128i* ) &quantCoef[x] ), vadd, vqBits, scaledEven, scaledOdd );
      absSum = _mm_add_epi32( absSum, mag );

      const __m128i magEven = _mm_and_si128( mag, _mm_set1_epi64x( 0xffffffff ) );
      const __m128i magOdd  = _mm_srli_epi64( mag, 32 );
      const __m128i remEven = _mm_srl_epi64( _mm_sub_epi64( scaledEven, _mm_sll_epi64( magEven, vqBits ) ), vqBits8 );
      const __m128i remOdd  = _mm_srl_epi64( _mm_sub_epi64( scaledOdd, _mm_sll_epi64( magOdd, vqBits ) ), vqBits8 );
      _mm_storeu_si128( ( __m128i* ) &deltaU[x], _mm_blend_epi16( remEven, _mm_slli_epi64( remOdd, 32 ), 0xCC ) );

      const __m128i negative = _mm_srai_epi32( c, 31 );
      __m128i lev = _mm_sub_epi32( _mm_xor_si128( mag, negative ), negative );
      lev         = _mm_min_epi32( _mm_max_epi32( lev, levelMin ), levelMax );
      _vv_storel_epi64( ( __m128i* ) &level[x], _mm_packs_epi32( lev, lev ) );
    }
  }
#ifdef USE_AVX2
  absSum = _mm_add_epi32( absSum, _mm_add_epi32( _mm256_castsi256_si128( absSum256 ), _mm256_extracti128_si256( absSum256, 1 ) ) );
#endif
  return sumOfLanes_epi32( absSum );
}

// ---------------------------------------------------------------------------------------------------------------------
// The tunes grain and film (Quant.h: xQuantNearest, xLastLevelScanPos, xRaisableLevels)
// ---------------------------------------------------------------------------------------------------------------------

// Quant::xQuantNearest: quantMagnitudes with half a step for the rounding, clipped to maxLevel (the magnitudes fit 31
// bits, so their low 32 bits compare as the C code's 64-bit values), the signed levels packed to 16 bits. perPosScale:
// a scale per coefficient (quantCoef) or the flat one.
template<X86_VEXT vext, bool perPosScale>
static TCoeff quantNearestRows( const TCoeff* coef, const int* quantCoef, int scale, ptrdiff_t stride, int width, int height,
                                int shift, TCoeff maxLevel, TCoeffSig* level )
{
  if( width == stride )   // rows without gaps: one long row
  {
    width *= height;
    height = 1;
  }
  CHECKD( width % 4 != 0, "rows of 4, 8, 16 ... coefficients" );
  CHECKD( maxLevel > 32767, "levels fit 16 bits" );
  const int64_t add    = int64_t( 1 ) << ( shift - 1 );
  const __m128i vshift = _mm_cvtsi32_si128( shift );
  const __m128i vadd   = _mm_set1_epi64x( add );
  const __m128i vscale = _mm_set1_epi32( scale );
  const __m128i vmax   = _mm_set1_epi32( maxLevel );
  __m128i       absSum = _mm_setzero_si128();
#ifdef USE_AVX2
  const __m256i vadd256   = _mm256_set1_epi64x( add );
  const __m256i vscale256 = _mm256_set1_epi32( scale );
  const __m256i vmax256   = _mm256_set1_epi32( maxLevel );
  __m256i       absSum256 = _mm256_setzero_si256();
#endif
  for( int y = 0; y < height; y++, coef += stride, level += stride )
  {
    const int* rowScale = perPosScale ? quantCoef + y * stride : nullptr;
    int x = 0;
#ifdef USE_AVX2
    if( vext >= AVX2 )
    {
      for( ; x + 8 <= width; x += 8 )
      {
        const __m256i c = _mm256_loadu_si256( ( const __m256i* ) &coef[x] );
        const __m256i q = perPosScale ? _mm256_loadu_si256( ( const __m256i* ) &rowScale[x] ) : vscale256;
        __m256i scaledEven, scaledOdd;
        const __m256i mag = _mm256_min_epi32( quantMagnitudes8_AVX2( _mm256_abs_epi32( c ), q, vadd256, vshift, scaledEven, scaledOdd ), vmax256 );
        absSum256 = _mm256_add_epi32( absSum256, mag );

        const __m256i negative = _mm256_srai_epi32( c, 31 );   // -magnitude where coef < 0: ( mag ^ -1 ) + 1
        const __m256i lev      = _mm256_sub_epi32( _mm256_xor_si256( mag, negative ), negative );
        _mm_storeu_si128( ( __m128i* ) &level[x], _mm_packs_epi32( _mm256_castsi256_si128( lev ), _mm256_extracti128_si256( lev, 1 ) ) );
      }
    }
#endif
    for( ; x < width; x += 4 )
    {
      const __m128i c = _mm_loadu_si128( ( const __m128i* ) &coef[x] );
      const __m128i q = perPosScale ? _mm_loadu_si128( ( const __m128i* ) &rowScale[x] ) : vscale;
      __m128i scaledEven, scaledOdd;
      const __m128i mag = _mm_min_epi32( quantMagnitudes4_SSE( _mm_abs_epi32( c ), q, vadd, vshift, scaledEven, scaledOdd ), vmax );
      absSum = _mm_add_epi32( absSum, mag );

      const __m128i negative = _mm_srai_epi32( c, 31 );
      const __m128i lev      = _mm_sub_epi32( _mm_xor_si128( mag, negative ), negative );
      _vv_storel_epi64( ( __m128i* ) &level[x], _mm_packs_epi32( lev, lev ) );
    }
  }
#ifdef USE_AVX2
  absSum = _mm_add_epi32( absSum, _mm_add_epi32( _mm256_castsi256_si128( absSum256 ), _mm256_extracti128_si256( absSum256, 1 ) ) );
#endif
  return sumOfLanes_epi32( absSum );
}

template<X86_VEXT vext>
static TCoeff quantNearestSIMD( const TCoeff* coef, const int* quantCoef, int scale, ptrdiff_t stride, int width, int height,
                                int shift, TCoeff maxLevel, TCoeffSig* level )
{
  return quantCoef ? quantNearestRows<vext, true >( coef, quantCoef, scale, stride, width, height, shift, maxLevel, level )
                   : quantNearestRows<vext, false>( coef, quantCoef, scale, stride, width, height, shift, maxLevel, level );
}

// Quant::xLastLevelScanPos. A 4x4 sub-block's 16 levels are packed to one byte each (the saturation keeps them apart
// from 0), compared with 0 and put in scan order (g_sbbScanToRasterPos), so the highest bit of the inverted byte mask is
// the sub-block's last level. AVX2 tests two sub-blocks at a time, the later one in the upper half. Like the
// C code's backward search, it returns at the first sub-block (from the end) that has a level.
static inline __m128i sbbLevelsAsBytes( const TCoeffSig* sbb, int width )
{
  const __m128i rows01 = _mm_unpacklo_epi64( _vv_loadl_epi64( ( const __m128i* ) sbb ), _vv_loadl_epi64( ( const __m128i* ) ( sbb + width ) ) );
  const __m128i rows23 = _mm_unpacklo_epi64( _vv_loadl_epi64( ( const __m128i* ) ( sbb + 2 * width ) ), _vv_loadl_epi64( ( const __m128i* ) ( sbb + 3 * width ) ) );
  return _mm_packs_epi16( rows01, rows23 );
}

template<X86_VEXT vext>
static int lastLevelScanPosSIMD( const TCoeffSig* level, int width, const ScanElement* scan, int numScanPos, int log2SbbWidth, int log2SbbHeight )
{
  if( log2SbbWidth != 2 || log2SbbHeight != 2 )
  {
    return Quant::lastLevelScanPosCore( level, width, scan, numScanPos, log2SbbWidth, log2SbbHeight );
  }
  CHECKD( numScanPos % 16 != 0, "whole 4x4 sub-blocks" );
  const __m128i scanToRaster = _mm_loadu_si128( ( const __m128i* ) g_sbbScanToRasterPos );
  int sbbStart = numScanPos - 16;
#ifdef USE_AVX2
  if( vext >= AVX2 )
  {
    const __m256i scanToRaster256 = _mm256_broadcastsi128_si256( scanToRaster );
    for( ; sbbStart >= 16; sbbStart -= 32 )
    {
      const __m256i bytes   = _mm256_inserti128_si256( _mm256_castsi128_si256( sbbLevelsAsBytes( level + scan[sbbStart - 16].idx, width ) ),
                                                       sbbLevelsAsBytes( level + scan[sbbStart].idx, width ), 1 );
      const __m256i isZero  = _mm256_cmpeq_epi8( _mm256_shuffle_epi8( bytes, scanToRaster256 ), _mm256_setzero_si256() );
      const uint32_t nonZero = ~uint32_t( _mm256_movemask_epi8( isZero ) );
      if( nonZero )
      {
        return sbbStart - 16 + Log2( nonZero );
      }
    }
  }
#endif
  for( ; sbbStart >= 0; sbbStart -= 16 )
  {
    const __m128i  isZero  = _mm_cmpeq_epi8( _mm_shuffle_epi8( sbbLevelsAsBytes( level + scan[sbbStart].idx, width ), scanToRaster ), _mm_setzero_si128() );
    const uint32_t nonZero = ~uint32_t( _mm_movemask_epi8( isZero ) ) & 0xffff;
    if( nonZero )
    {
      return sbbStart + Log2( nonZero );
    }
  }
  return -1;
}

// Quant::xRaisableLevels. In 64 bits per coefficient (the even and odd 32-bit lanes apart, as in quantMagnitudes):
// w = 16 x ( scaled - ( |level| << shift ) ) - low lies in [ 0, span ] (span = high - low) exactly when neither w nor
// span - w is negative, i.e. when the sign bit of their OR is clear. Returns that OR; absLevel is zero-extended.
static inline __m128i outsideRaiseRange_SSE( __m128i scaled, __m128i absLevel, __m128i shift, __m128i low, __m128i span )
{
  const __m128i w = _mm_sub_epi64( _mm_slli_epi64( _mm_sub_epi64( scaled, _mm_sll_epi64( absLevel, shift ) ), 4 ), low );
  return _mm_or_si128( w, _mm_sub_epi64( span, w ) );
}

#ifdef USE_AVX2
static inline __m256i outsideRaiseRange_AVX2( __m256i scaled, __m256i absLevel, __m128i shift, __m256i low, __m256i span )
{
  const __m256i w = _mm256_sub_epi64( _mm256_slli_epi64( _mm256_sub_epi64( scaled, _mm256_sll_epi64( absLevel, shift ) ), 4 ), low );
  return _mm256_or_si256( w, _mm256_sub_epi64( span, w ) );
}
#endif

template<X86_VEXT vext, bool perPosScale>
static void raisableLevelsRows( const TCoeff* coef, const int* quantCoef, int scale, const TCoeffSig* level, ptrdiff_t stride,
                                int width, int height, int shift, int threshold16, TCoeffSig* mask )
{
  if( width == stride )   // rows without gaps: one long row
  {
    width *= height;
    height = 1;
  }
  CHECKD( width % 4 != 0, "rows of 4, 8, 16 ... coefficients" );
  CHECKD( threshold16 <= 0 || threshold16 >= 16, "0 < threshold16 < 16" );
  const int64_t low     = int64_t( threshold16 ) << shift;
  const int64_t span    = int64_t( 32 - 2 * threshold16 ) << shift;
  const __m128i vshift  = _mm_cvtsi32_si128( shift );
  const __m128i vlow    = _mm_set1_epi64x( low );
  const __m128i vspan   = _mm_set1_epi64x( span );
  const __m128i vscale  = _mm_set1_epi32( scale );
  const __m128i evenLow = _mm_set1_epi64x( 0xffffffff );
  const __m128i allOnes = _mm_set1_epi32( -1 );
#ifdef USE_AVX2
  const __m256i vlow256    = _mm256_set1_epi64x( low );
  const __m256i vspan256   = _mm256_set1_epi64x( span );
  const __m256i vscale256  = _mm256_set1_epi32( scale );
  const __m256i evenLow256 = _mm256_set1_epi64x( 0xffffffff );
#endif
  for( int y = 0; y < height; y++, coef += stride, level += stride, mask += stride )
  {
    const int* rowScale = perPosScale ? quantCoef + y * stride : nullptr;
    int x = 0;
#ifdef USE_AVX2
    if( vext >= AVX2 )
    {
      for( ; x + 8 <= width; x += 8 )
      {
        const __m256i absCoef  = _mm256_abs_epi32( _mm256_loadu_si256( ( const __m256i* ) &coef[x] ) );
        const __m256i q        = perPosScale ? _mm256_loadu_si256( ( const __m256i* ) &rowScale[x] ) : vscale256;
        const __m256i absLevel = _mm256_abs_epi32( _mm256_cvtepi16_epi32( _mm_loadu_si128( ( const __m128i* ) &level[x] ) ) );
        const __m256i outEven  = outsideRaiseRange_AVX2( _mm256_mul_epi32( absCoef, q ), _mm256_and_si256( absLevel, evenLow256 ), vshift, vlow256, vspan256 );
        const __m256i outOdd   = outsideRaiseRange_AVX2( _mm256_mul_epi32( _mm256_srli_epi64( absCoef, 32 ), _mm256_srli_epi64( q, 32 ) ),
                                                         _mm256_srli_epi64( absLevel, 32 ), vshift, vlow256, vspan256 );
        // the sign of each 64-bit result (its upper 32 bits) into the lane of its coefficient, then over the whole lane
        const __m256i outside  = _mm256_srai_epi32( _mm256_blend_epi32( _mm256_srli_epi64( outEven, 32 ), outOdd, 0xAA ), 31 );
        const __m256i reject   = _mm256_or_si256( outside, _mm256_cmpeq_epi32( absLevel, _mm256_setzero_si256() ) );
        const __m128i reject16 = _mm_packs_epi32( _mm256_castsi256_si128( reject ), _mm256_extracti128_si256( reject, 1 ) );
        _mm_storeu_si128( ( __m128i* ) &mask[x], _mm_xor_si128( reject16, allOnes ) );
      }
    }
#endif
    for( ; x < width; x += 4 )
    {
      const __m128i absCoef  = _mm_abs_epi32( _mm_loadu_si128( ( const __m128i* ) &coef[x] ) );
      const __m128i q        = perPosScale ? _mm_loadu_si128( ( const __m128i* ) &rowScale[x] ) : vscale;
      const __m128i absLevel = _mm_abs_epi32( _mm_cvtepi16_epi32( _vv_loadl_epi64( ( const __m128i* ) &level[x] ) ) );
      const __m128i outEven  = outsideRaiseRange_SSE( _mm_mul_epi32( absCoef, q ), _mm_and_si128( absLevel, evenLow ), vshift, vlow, vspan );
      const __m128i outOdd   = outsideRaiseRange_SSE( _mm_mul_epi32( _mm_srli_epi64( absCoef, 32 ), _mm_srli_epi64( q, 32 ) ),
                                                      _mm_srli_epi64( absLevel, 32 ), vshift, vlow, vspan );
      const __m128i outside  = _mm_srai_epi32( _mm_blend_epi16( _mm_srli_epi64( outEven, 32 ), outOdd, 0xCC ), 31 );
      const __m128i reject   = _mm_or_si128( outside, _mm_cmpeq_epi32( absLevel, _mm_setzero_si128() ) );
      _vv_storel_epi64( ( __m128i* ) &mask[x], _mm_xor_si128( _mm_packs_epi32( reject, reject ), allOnes ) );
    }
  }
}

template<X86_VEXT vext>
static void raisableLevelsSIMD( const TCoeff* coef, const int* quantCoef, int scale, const TCoeffSig* level, ptrdiff_t stride,
                                int width, int height, int shift, int threshold16, TCoeffSig* mask )
{
  if( quantCoef )
    raisableLevelsRows<vext, true >( coef, quantCoef, scale, level, stride, width, height, shift, threshold16, mask );
  else
    raisableLevelsRows<vext, false>( coef, quantCoef, scale, level, stride, width, height, shift, threshold16, mask );
}

template<X86_VEXT vext>
void Quant::_initQuantX86()
{
  xDeQuant       = DeQuantCoreSIMD<vext>;
  xQuant         = QuantCoreSIMD  <vext>;
  xNeedRdoq      = NeedRdoqSIMD   <vext>;
  xDeQuantScaled  = deQuantScaledSIMD <vext>;
  xQuantScaled    = quantScaledSIMD   <vext>;
  xNeedRdoqScaled = needRdoqScaledSIMD<vext>;
  xQuantNearest     = quantNearestSIMD    <vext>;
  xLastLevelScanPos = lastLevelScanPosSIMD<vext>;
  xRaisableLevels   = raisableLevelsSIMD  <vext>;
  xFindFirstPos  = findFirstPosSIMD<vext>;
  xAllZeroLevels4x4 = allZeroLevels4x4SIMD<vext>;
  xFwdResDPCM    = fwdResDPCM_SIMD<vext>;
  xInvResDPCMVer = invResDPCMVer_SIMD<vext>;
}
template void Quant::_initQuantX86<SIMDX86>();


} // namespace vvenc

//! \}

#endif // TARGET_SIMD_X86

