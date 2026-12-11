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
  \ingroup vvenclibtest
  \file    vvenclibtest.cpp
  \brief   This vvenclibtest.cpp file contains the main entry point of the test application.
*/

#include <iostream>

#include <stdio.h>
#include <string>
#include <fstream>
#include <cstring>
#include <vector>
#include <tuple>
#include <unordered_set>

#include "vvenc/version.h"
#include "vvenc/vvenc.h"

#define TEST(x)     { int res = x; g_numTests++; g_numFails += res;  if( g_verbose ) if(res) { std::cerr << "\n test failed: In function "  << __FUNCTION__ << "\" ln " <<  __LINE__;} }
#define TESTT(x,w)  { int res = x; g_numTests++; g_numFails += res;  if( g_verbose ) if(res) { std::cerr << "\n" << w << "\n test failed: In function "  << __FUNCTION__ << "\" ln " <<  __LINE__;} }
#define ERROR(w)    { g_numTests++; g_numFails ++;                   if( g_verbose ) std::cerr << "\n" << w << " test failed: In function "  << __FUNCTION__ << "\" ln " <<  __LINE__; }

int g_numTests = 0; 
int g_numFails = 0;
int g_verbose = 0;

int testLibCallingOrder();     // check invalid caling order
int testLibParameterRanges();  // single parameter rangewew checks 
int testInvalidInputParams();  // input Buffer does not match
int testSDKDefaultBehaviour(); // check default behaviour when using in sdk
int testStringApiInterface();  // check behaviour when using in sdk by using string api
int testTimestamps();          // check behaviour when using in sdk by using string api

int main( int argc, char* argv[] )
{
  int testId = -1;
  if( argc > 1 )
  {
    bool printHelp = false;
    if( 0 == strcmp( argv[1] ,"-h") || 0  == strcmp( argv[1], "--help"))
    {
      printHelp = true;
    }
    else
    {
      testId = atoi(argv[1]);
      printHelp = ( testId < 1 || testId > 6 );
    }

    if( printHelp )
    {
      printf( "venclibtest <test> [1..5]\n");
      return -1;
    }
  }

  g_numTests = 0; 
  g_numFails = 0;
  g_verbose = 1;

  switch( testId )
  {
  case 1:
  {
    testLibParameterRanges(); 
    break;
  }
  case 2: 
  {
    testLibCallingOrder(); 
    break;
  }
  case 3: 
  {
    testInvalidInputParams(); 
    break;
  }
  case 4:
  {
    testSDKDefaultBehaviour();
    break;
  }
  case 5:
  {
    testStringApiInterface();
    break;
  }
  case 6:
  {
    testTimestamps();
    break;
  }
  default:
    testLibParameterRanges();
    testLibCallingOrder();
    testInvalidInputParams();
    testSDKDefaultBehaviour();
    testStringApiInterface();
    testTimestamps();
    break;
  }

  if( g_numTests == 0 )
  {
    std::cerr << "\n\n no test available";
    return -1;
  }

  if( g_numFails == 0 )
  {
    std::cerr << "\n\n all of " << g_numTests << " tests succeeded"; 
  }
  else
  {
    std::cerr << "\n\n" << g_numFails << " out of " << g_numTests << " tests failed"; 
  }
  return g_numFails;
}


void fillEncoderParameters( vvenc_config& rcEncCfg, bool callInitCfgParameter = true )
{
  rcEncCfg.m_SourceWidth                = 176;                 // luminance width of input picture
  rcEncCfg.m_SourceHeight               = 144;                 // luminance height of input picture
  rcEncCfg.m_GOPSize                    = 16;                  // gop size (1: intra only, 16, 32: hierarchical b frames)
  rcEncCfg.m_DecodingRefreshType        = VVENC_DRT_CRA;             // intra period refresh type
  rcEncCfg.m_IntraPeriod                = 32;                  // intra period for IDR/CDR intra refresh/RAP flag (should be a factor of m_iGopSize)
  rcEncCfg.m_verbosity                  = VVENC_SILENT;              // log level > 4 (VERBOSE) enables psnr/rate output
  rcEncCfg.m_FrameRate                  = 60;                  // temporal rate (fps)
  rcEncCfg.m_FrameScale                 = 1;                   // temporal scale (fps)
  rcEncCfg.m_numThreads                 = 0;                   // number of worker threads (should not exceed the number of physical cpu's)
  rcEncCfg.m_usePerceptQPA              = true;                // perceptual QP adaptation (false: off, true: on)
  rcEncCfg.m_inputBitDepth[0]           = 8;                   // 8bit input
  rcEncCfg.m_internalBitDepth[0]        = 10;                  // 10bit internal

  rcEncCfg.m_internChromaFormat         =  VVENC_CHROMA_420;

  vvenc_init_preset(  &rcEncCfg, vvencPresetMode::VVENC_FASTER );
  if( callInitCfgParameter )
  {
    vvenc_init_config_parameter( &rcEncCfg );
  }
}

void defaultSDKInit( vvenc_config& rcEncCfg, int targetBitrate, bool callInitCfgParameter = false )
{
  vvenc_init_default( &rcEncCfg, 176,144,60, targetBitrate, VVENC_AUTO_QP, vvencPresetMode::VVENC_MEDIUM );

  if( callInitCfgParameter )
  {
    vvenc_init_config_parameter( &rcEncCfg );
  }
}

void fillInputPic( vvencYUVBuffer* pcYuvBuffer, const short val = 512 )
{
  for( int n = 0; n < VVENC_MAX_NUM_COMP; n++)
  {
    const int size = pcYuvBuffer->planes[n].stride * pcYuvBuffer->planes[n].height;
    std::fill_n( static_cast<short*> (pcYuvBuffer->planes[n].ptr), size, val );
  }
}

template< typename T, typename V = int>
int testParamList( const std::string& w, T& testParam, vvenc_config& vvencParams, const std::vector<V>& testValues, const bool expectedFail = false )
{
  vvencEncoder *enc = vvenc_encoder_create();

  const int numFails = g_numFails;
  const T savedTestParam = testParam;

  for( auto testVal : testValues )
  {
    testParam = (T)testVal;
    try
    {
      // initialize the encoder
      TESTT( expectedFail == ( 0 == vvenc_check_config( enc, &vvencParams ) ), "\n" << w << "==" << testVal << " expected " << ( expectedFail ? "failure" : "success" ) );
    }
    catch ( ... )
    {
      ERROR( "\nCaught Exception " << w << "==" << testVal << " expected " << ( expectedFail ? "failure" : "success" ) ); //fail due to exception 
    }
  }

  vvenc_encoder_close( enc );

  //restore original test param
  testParam = savedTestParam;
  return numFails == g_numFails ? 0 : 1;
}

// The options of the psychovisual tunes alone, without a tune
static void testTuneOptionRanges( const vvenc_config& defaults )
{
  vvenc_config c = defaults;
  c.m_usePerceptQPA   = false;
  c.m_DepQuantEnabled = false;
  testParamList( "AcBias",                c.m_acBiasVal,             c, { 0, (int)VVENC_SET_AC_BIAS( 1.0 ), (int)VVENC_SET_AC_BIAS( 8.0 ) } );
  testParamList( "AcBias",                c.m_acBiasVal,             c, { VVENC_SET_AC_BIAS( 8.0 ) + 1 }, true );
  testParamList( "TxBias",                c.m_txBias,                c, { 0, 1, 3 } );
  testParamList( "TxBias",                c.m_txBias,                c, { -1, 4 }, true );
  testParamList( "SharpTX",               c.m_sharpTx,               c, { 0, 1 } );
  testParamList( "SharpTX",               c.m_sharpTx,               c, { -1, 2 }, true );
  testParamList( "NoiseNormStrength",     c.m_noiseNormStrength,     c, { 0, 4 } );
  testParamList( "NoiseNormStrength",     c.m_noiseNormStrength,     c, { -1, 5 }, true );
  testParamList( "Sharpness",             c.m_sharpness,             c, { 0, 7 } );
  testParamList( "Sharpness",             c.m_sharpness,             c, { -1, 8 }, true );
  testParamList( "LuminanceQpBias",       c.m_luminanceQpBias,       c, { 0, 100 } );
  testParamList( "LuminanceQpBias",       c.m_luminanceQpBias,       c, { -1, 101 }, true );
  testParamList( "QpScaleCompressStrength", c.m_qpScaleCompressStrengthVal, c, { 0 } );
  testParamList( "QpScaleCompressStrength", c.m_qpScaleCompressStrengthVal, c, { (int)VVENC_SET_QP_SCALE_COMPRESS_STRENGTH( 1.0 ) }, true );   // needs a tune
  c.m_DepQuantEnabled = true;
  testParamList( "DepQuant, SharpTX",           c.m_sharpTx,           c, { 1 }, true );
  testParamList( "DepQuant, NoiseNormStrength", c.m_noiseNormStrength, c, { 1 }, true );

  c = defaults;
  c.m_qmMin = c.m_chromaQmMin = 4;
  c.m_qmMax = c.m_chromaQmMax = 8;
  testParamList( "MinQmLevel",            c.m_qmMin,                 c, { 0, 8 } );
  testParamList( "MinQmLevel",            c.m_qmMin,                 c, { -1, 9 }, true );
  testParamList( "MaxQmLevel",            c.m_qmMax,                 c, { 4, 15 } );
  testParamList( "MaxQmLevel",            c.m_qmMax,                 c, { 3, 16 }, true );
  testParamList( "MinChromaQmLevel",      c.m_chromaQmMin,           c, { 0, 8 } );
  testParamList( "MinChromaQmLevel",      c.m_chromaQmMin,           c, { -1, 9 }, true );
  testParamList( "MaxChromaQmLevel",      c.m_chromaQmMax,           c, { 4, 15 } );
  testParamList( "MaxChromaQmLevel",      c.m_chromaQmMax,           c, { 3, 16 }, true );

  c = defaults;
  c.m_vvencMCTF.MCTF = 2;
  testParamList( "TFStrength",            c.m_tfStrength,            c, { -1, 0, 4 } );
  testParamList( "TFStrength",            c.m_tfStrength,            c, { -2, 5 }, true );
  c.m_vvencMCTF.MCTF = 0;
  testParamList( "MCTF=0, TFStrength",    c.m_tfStrength,            c, { 0 }, true );

  // the variance boost replaces QPA, LumaLevelToDeltaQP and, without a tune, the CU tree's block QPs
  c = defaults;
  c.m_usePerceptQPA          = false;
  c.m_blockImportanceMapping = 0;
  testParamList( "VarianceBoostStrength", c.m_varianceBoostStrength, c, { 0, 1, 4 } );
  testParamList( "VarianceBoostStrength", c.m_varianceBoostStrength, c, { -1, 5 }, true );
  testParamList( "VarianceOctile",        c.m_varianceOctile,        c, { 1, 8 } );
  testParamList( "VarianceOctile",        c.m_varianceOctile,        c, { 0, 9 }, true );
  testParamList( "VarianceBoostCurve",    c.m_varianceBoostCurve,    c, { -1, 0, 3 } );
  testParamList( "VarianceBoostCurve",    c.m_varianceBoostCurve,    c, { -2, 1, 4 }, true );
  c.m_varianceBoostStrength = 1;
  testParamList( "VarianceBoostStrength=1, BIM", c.m_blockImportanceMapping, c, { 0 } );
  testParamList( "VarianceBoostStrength=1, BIM", c.m_blockImportanceMapping, c, { 1 }, true );
  testParamList<bool, bool>( "VarianceBoostStrength=1, PerceptQPA", c.m_usePerceptQPA, c, { true }, true );
  testParamList( "VarianceBoostStrength=1, LumaLevelToDeltaQPMode", c.m_lumaLevelToDeltaQPEnabled, c, { 1 }, true );
}

// vvenc_init_tune, and the settings the tunes refuse: each is checked to be valid with the tune's own setting first
static void testTuneRanges( const vvenc_config& defaults )
{
  vvenc_config c = defaults;
  TESTT( vvenc_init_tune( &c, (vvencTuneMode)3 ) == 0, "\nvvenc_init_tune( 3 ) expected failure" );
  TESTT( vvenc_init_tune( &c, VVENC_TUNE_GRAIN ) != 0, "\nvvenc_init_tune( grain ) expected success" );
  testParamList( "Tune grain, Tune",          c.m_tune,                   c, { (int)VVENC_TUNE_GRAIN } );
  testParamList( "Tune grain, Tune",          c.m_tune,                   c, { -1, 3 }, true );
  testParamList<bool, bool>( "Tune grain, PerceptQPA", c.m_usePerceptQPA, c, { true }, true );
  testParamList( "Tune grain, BIM",           c.m_blockImportanceMapping, c, { 1 } );
  testParamList( "Tune grain, BIM",           c.m_blockImportanceMapping, c, { 0, 2 }, true );
  testParamList( "Tune grain, CuTreePicStrength", c.m_cuTreePicStrength,  c, { (int)VVENC_SET_CUTREE_PIC_STRENGTH( 2.0 ) }, true );
  testParamList( "Tune grain, IntraPeriod",   c.m_IntraPeriod,            c, { 1 }, true );
  testParamList<bool, bool>( "Tune grain, PicReordering", c.m_picReordering, c, { false }, true );
  testParamList( "Tune grain, InternalBitDepth", c.m_internalBitDepth[0], c, { 10 } );
  testParamList( "Tune grain, InternalBitDepth", c.m_internalBitDepth[0], c, { 8 }, true );
  testParamList( "Tune grain, CostMode",      c.m_costMode,               c, { (int)VVENC_COST_LOSSLESS_CODING }, true );
  c.m_RCTargetBitrate = 1000000;
  testParamList( "Tune grain, bitrate, NumPasses", c.m_RCNumPasses,       c, { 2 } );
  testParamList( "Tune grain, bitrate, NumPasses", c.m_RCNumPasses,       c, { 1 }, true );

  c = defaults;
  TESTT( vvenc_init_tune( &c, VVENC_TUNE_FILM ) != 0, "\nvvenc_init_tune( film ) expected success" );
  testParamList( "Tune film, MCTF",           c.m_vvencMCTF.MCTF,         c, { 2 } );
  testParamList( "Tune film, MCTF",           c.m_vvencMCTF.MCTF,         c, { 0 }, true );
  testParamList<bool, bool>( "Tune film, LoopFilterDisable", c.m_bLoopFilterDisable, c, { true }, true );

  // none: the tune's options back to off
  TESTT( vvenc_init_tune( &c, VVENC_TUNE_NONE ) != 0, "\nvvenc_init_tune( none ) expected success" );
  TESTT( c.m_tune != VVENC_TUNE_NONE || c.m_acBiasVal != 0 || c.m_txBias != 0 || c.m_varianceBoostStrength != 0 || c.m_qmMin != 15,
         "\nvvenc_init_tune( none ) expected the tune's options off" );
}

int testLibParameterRanges()
{
  vvenc_config vvencParams;
  vvenc_config_default( &vvencParams );

  fillEncoderParameters( vvencParams, false );

  testParamList( "poc0idr=-1, DecodingRefreshType",        vvencParams.m_DecodingRefreshType,        vvencParams, { 1, 2, 4, 5, 6 } );
  testParamList( "poc0idr=-1, DecodingRefreshType",        vvencParams.m_DecodingRefreshType,        vvencParams, { -1, 0, 3, 7 }, true );
  vvencParams.m_poc0idr = 0;
  testParamList( "poc0idr=0, DecodingRefreshType",         vvencParams.m_DecodingRefreshType,        vvencParams, { 1, 2, 4, 5 } );
  testParamList( "poc0idr=0, DecodingRefreshType",         vvencParams.m_DecodingRefreshType,        vvencParams, { -1, 0, 3, 6, 7 }, true );
  vvencParams.m_poc0idr = 1;
  testParamList( "poc0idr=1, DecodingRefreshType",         vvencParams.m_DecodingRefreshType,        vvencParams, { 1, 2, 5, 6 } );
  testParamList( "poc0idr=1, DecodingRefreshType",         vvencParams.m_DecodingRefreshType,        vvencParams, { -1, 0, 3, 4, 7 }, true );
  vvencParams.m_poc0idr = -1;

  testParamList( "Level",                                  vvencParams.m_level,                      vvencParams, { 32,35,48,51,64,67,80,83,86,96,99,102 } );
  testParamList( "Level",                                  vvencParams.m_level,                      vvencParams, { 16,15,31,255,256 }, true ); // level 1 is not enough for 176x144p60 just because of the sample rate
                                                                                                                                                // level 15.1 is not available for the main_10 profile

  //  testParamList( "LogLevel",                               vvencParams.msgLevel,                   vvencParams, { 0,1,2,3,4,5,6} );
  //  testParamList( "LogLevel",                               vvencParams.msgLevel,                   vvencParams, {-1,7,8}, true );

  testParamList( "Profile",                                vvencParams.m_profile,                    vvencParams, { 0,1,17,33,49,65,81,97,113 } );
  testParamList( "Profile",                                vvencParams.m_profile,                    vvencParams, { 2,3,5,6,7,8,9,114 }, true );
//  testParamList( "Profile",                                vvencParams.profile,                    vvencParams, { 1,3,9 } );
//  testParamList( "Profile",                                vvencParams.profile,                    vvencParams, { -1,0,2,4,5,6,7,8,10 }, true );

  testParamList( "Tier",                                   vvencParams.m_levelTier,                  vvencParams, { 0,1 } );
  testParamList( "Tier",                                   vvencParams.m_levelTier,                  vvencParams, { -1,2 }, true );

  testParamList( "GOPSize",                                vvencParams.m_GOPSize,                    vvencParams, { 16,32 } );
  vvencParams.m_IntraPeriod = 1;
  vvencParams.m_poc0idr = 1;
  testParamList( "GOPSize",                                vvencParams.m_GOPSize,                    vvencParams, { 1 } );
  vvencParams.m_IntraPeriod = 32;
  vvencParams.m_poc0idr = 0;
  testParamList( "GOPSize",                                vvencParams.m_GOPSize,                    vvencParams, { -1,0,33,64,128 }, true ); //th is this intended
  vvencParams.m_poc0idr = -1;

  // without threads there are no parallel GOPs, neither with IFP nor read ahead without it
  testParamList( "NumParallelGOPs, no threads",            vvencParams.m_numParallelGOPs,            vvencParams, { -1,0 } );
  testParamList( "NumParallelGOPs, no threads",            vvencParams.m_numParallelGOPs,            vvencParams, { 1,4 }, true );
  vvencParams.m_numThreads = 4;
  testParamList( "NumParallelGOPs, read ahead",            vvencParams.m_numParallelGOPs,            vvencParams, { -1,0,1,2,4 } );
  testParamList( "NumParallelGOPs, read ahead",            vvencParams.m_numParallelGOPs,            vvencParams, { -2 }, true );
  vvencParams.m_ifp = 1;
  testParamList( "NumParallelGOPs, IFP",                   vvencParams.m_numParallelGOPs,            vvencParams, { -1,0,1,2 } );
  vvencParams.m_ifp = -1;
  vvencParams.m_numThreads = 0;

  testParamList( "Width",                                  vvencParams.m_SourceWidth,                vvencParams, { 320,1920,3840 } );
  testParamList( "Width",                                  vvencParams.m_SourceWidth,                vvencParams, { -1,0 }, true );

  testParamList( "Height",                                 vvencParams.m_SourceHeight,               vvencParams, { 16,32,1080,1088 } );
  testParamList( "Height",                                 vvencParams.m_SourceHeight,               vvencParams, { -1,0 }, true );

  testParamList( "poc0idr=-1, IDRPeriod",                  vvencParams.m_IntraPeriod,                vvencParams, { -1,1,16,17,24,25,32,48,50,60, 0 } );
  testParamList( "poc0idr=-1, IDRPeriod",                  vvencParams.m_IntraPeriod,                vvencParams, { -2 }, true );
  vvencParams.m_poc0idr = 0;
  testParamList( "poc0idr=0, IDRPeriod",                   vvencParams.m_IntraPeriod,                vvencParams, { -1,16,17,24,25,32,48,50,60, 0 } );
  testParamList( "poc0idr=0, IDRPeriod",                   vvencParams.m_IntraPeriod,                vvencParams, { -2, 1 }, true );
  vvencParams.m_poc0idr = 1;
  testParamList( "poc0idr=1, IDRPeriod",                   vvencParams.m_IntraPeriod,                vvencParams, { -1,1,16,17,24,25,32,48,50,60, 0 } );
  testParamList( "poc0idr=1, IDRPeriod",                   vvencParams.m_IntraPeriod,                vvencParams, { -2 }, true );
  vvencParams.m_poc0idr = -1;

  testParamList( "Qp",                                     vvencParams.m_QP,                         vvencParams, { VVENC_AUTO_QP,0,1,2,3,4,51 } );
  testParamList( "Qp",                                     vvencParams.m_QP,                         vvencParams, { -2,64 }, true );
  testParamList( "QPFraction",                             vvencParams.m_QPFractionVal,              vvencParams, { 0,64,128,255 } );
  const int savedQP = vvencParams.m_QP;
  vvencParams.m_QP = 63;
  testParamList( "QP=63, QPFraction",                      vvencParams.m_QPFractionVal,              vvencParams, { 1,128 }, true );
  vvencParams.m_QP = savedQP;

//  testParamList( "Quality",                                vvencParams.quality,                    vvencParams, { 0,1,2,3,4 } );
//  testParamList( "Quality",                                vvencParams.quality,                    vvencParams, { -1,5 }, true );

  testParamList( "TargetBitRate",                          vvencParams.m_RCTargetBitrate,            vvencParams, { 0,1000000,20000000 } );
  testParamList( "TargetBitRate",                          vvencParams.m_RCTargetBitrate,            vvencParams, { -1,800000001 }, true );

  vvencParams.m_RCTargetBitrate = 1;
  testParamList( "NumPasses",                              vvencParams.m_RCNumPasses,                vvencParams, { 1,2 } );
  testParamList( "NumPasses",                              vvencParams.m_RCNumPasses,                vvencParams, { 0,3 }, true );
  vvencParams.m_RCTargetBitrate = 0;

  testParamList( "NumPasses",                              vvencParams.m_RCNumPasses,                vvencParams, { 1 } );
  testParamList( "NumPasses",                              vvencParams.m_RCNumPasses,                vvencParams, { 0,2 }, true );

  // MCTF level tilt: -1 (auto), 0 (off) or 1 (on)
  testParamList( "MCTFLevelTilt",                          vvencParams.m_vvencMCTF.MCTFLevelTilt,    vvencParams, { -1,0,1 } );
  testParamList( "MCTFLevelTilt",                          vvencParams.m_vvencMCTF.MCTFLevelTilt,    vvencParams, { 2 }, true );

  // block importance mapping: 0 (off), 1 (CU-tree) or 2 (from MCTF)
  testParamList( "BIM",                                    vvencParams.m_blockImportanceMapping,     vvencParams, { 0,1,2 } );
  testParamList( "BIM",                                    vvencParams.m_blockImportanceMapping,     vvencParams, { -1,3 }, true );
  testParamList( "CuTreeBlockSize",                        vvencParams.m_cuTreeBlockSize,            vvencParams, { -1,16,32 } );
  testParamList( "CuTreeBlockSize",                        vvencParams.m_cuTreeBlockSize,            vvencParams, { 0,8,64 }, true );

  // CU-tree picture QPs: only with the CU tree and random access; each refused case is checked to be valid with the
  // option off. Valid with a target bitrate and with a maximum rate.
  const vvenc_config savedParams = vvencParams;
  const auto picStrength = VVENC_SET_CUTREE_PIC_STRENGTH( 2.0 );
  vvencParams.m_blockImportanceMapping = 1;
  testParamList( "CuTreePicStrength",                      vvencParams.m_cuTreePicStrength,          vvencParams, { 0, picStrength } );
  vvencParams.m_blockImportanceMapping = 2;
  testParamList( "CuTreePicStrength",                      vvencParams.m_cuTreePicStrength,          vvencParams, { 0 } );
  testParamList( "CuTreePicStrength",                      vvencParams.m_cuTreePicStrength,          vvencParams, { picStrength }, true );
  vvencParams = savedParams;
  vvencParams.m_blockImportanceMapping = 1;
  vvencParams.m_IntraPeriod            = 1;
  testParamList( "CuTreePicStrength",                      vvencParams.m_cuTreePicStrength,          vvencParams, { 0 } );
  testParamList( "CuTreePicStrength",                      vvencParams.m_cuTreePicStrength,          vvencParams, { picStrength }, true );
  vvencParams = savedParams;
  vvencParams.m_blockImportanceMapping = 1;
  vvencParams.m_picReordering          = false;
  vvencParams.m_DecodingRefreshType    = VVENC_DRT_NONE;
  vvencParams.m_GOPSize                = 8;
  testParamList( "CuTreePicStrength",                      vvencParams.m_cuTreePicStrength,          vvencParams, { 0 } );
  testParamList( "CuTreePicStrength",                      vvencParams.m_cuTreePicStrength,          vvencParams, { picStrength }, true );
  vvencParams = savedParams;
  vvencParams.m_blockImportanceMapping = 1;
  vvencParams.m_RCTargetBitrate        = 1000000;
  testParamList( "CuTreePicStrength",                      vvencParams.m_cuTreePicStrength,          vvencParams, { 0, picStrength } );
  vvencParams = savedParams;
  vvencParams.m_blockImportanceMapping = 1;
  vvencParams.m_RCMaxBitrate           = 2000000;
  testParamList( "CuTreePicStrength",                      vvencParams.m_cuTreePicStrength,          vvencParams, { 0, picStrength } );
  vvencParams = savedParams;

  // the psychovisual tunes and their options
  testTuneOptionRanges( vvencParams );
  testTuneRanges( vvencParams );

  testParamList( "InputBitDepth",                          vvencParams.m_inputBitDepth[0],           vvencParams, { 8,10 } );
  testParamList( "InputBitDepth",                          vvencParams.m_inputBitDepth[0],           vvencParams, { 0,1,7,9,11 }, true );

  testParamList( "InternalBitDepth",                       vvencParams.m_internalBitDepth[0],        vvencParams, { 8,10 } );
  testParamList( "InternalBitDepth",                       vvencParams.m_internalBitDepth[0],        vvencParams, { 0,1,7,9,11 }, true );

//  vvencParams.temporalScale = 1;
//  testParamList( "TemporalRate",                           vvencParams.temporalRate,               vvencParams, { 1,25,30,50,60,100,120 } );
//  testParamList( "TemporalRate",                           vvencParams.temporalRate,               vvencParams, { -1,0/*,24*/ }, true );    //th is this intended
//
//  vvencParams.temporalScale = 1001;
//  testParamList( "TemporalRate",                           vvencParams.temporalRate,               vvencParams, { 24000,30000,60000 /*,1200000*/ } );
//  testParamList( "TemporalRate",                           vvencParams.temporalRate,               vvencParams, { -1,1,0,24 }, true );
  
  vvencParams.m_SourceWidth        = 832;
  vvencParams.m_SourceHeight       = 480;
  testParamList<bool, bool>( "PicPartition",               vvencParams.m_picPartitionFlag,           vvencParams, { 1 } );
  vvencParams.m_tileColumnWidth[0] = 5;
  vvencParams.m_tileRowHeight[0]   = 3;
  testParamList<bool, bool>( "PicPartition",               vvencParams.m_picPartitionFlag,           vvencParams, { 1 } );
  vvencParams.m_tileColumnWidth[0] = 4;
  vvencParams.m_tileRowHeight[0]   = 2;
  testParamList<bool, bool>( "PicPartition",               vvencParams.m_picPartitionFlag,           vvencParams, { 1 }, true );

  vvencParams.m_tileColumnWidth[0] = 0;
  vvencParams.m_tileRowHeight[0]   = 0;
  fillEncoderParameters( vvencParams, false );

  testParamList( "RPR",                                    vvencParams.m_rprEnabledFlag,             vvencParams, { -1, 0, 1 } );
  testParamList( "RPR",                                    vvencParams.m_rprEnabledFlag,             vvencParams, { -2, 2, 3 }, true );

//  testParamList( "ThreadCount",                            vvencParams.m_ThreadCount,                vvencParams, { 0,1,2,64 } );
//  testParamList( "ThreadCount",                            vvencParams.m_ThreadCount,                vvencParams, { -1,65 }, true );

  testParamList( "TicksPerSecond",                         vvencParams.m_TicksPerSecond,             vvencParams, { 90000,27000000,60,120,-1 } );
  testParamList( "TicksPerSecond",                         vvencParams.m_TicksPerSecond,             vvencParams, { -2,0, 50, 27000001 }, true );

  vvencParams.m_RCTargetBitrate = 0;
  testParamList( "useHrdParametersPresent",                   vvencParams.m_hrdParametersPresent,       vvencParams, { 0, 1 } );
  testParamList<bool, bool>( "useBufferingPeriodSEIEnabled",  vvencParams.m_bufferingPeriodSEIEnabled,  vvencParams, { true }, true );
  testParamList<bool, bool>( "usePictureTimingSEIEnabled",    vvencParams.m_pictureTimingSEIEnabled,    vvencParams, { true }, true );

  return 0;
}

// The film grain analysis' max temporal depth with the analysis on: 0 (the default) to 6, and with the look-ahead of
// the one-pass rate control only 0.
int checkFgaMaxTempDepth()
{
  struct Case { int targetBitrate; int maxTempDepth; bool valid; };
  const Case cases[] = { { 0, 0, true }, { 0, 6, true }, { 0, -1, false }, { 0, 7, false },
                         { 500000, 0, true }, { 500000, 1, false } };
  vvencEncoder* enc = vvenc_encoder_create();
  int result = 0;
  for( const Case& t : cases )
  {
    vvenc_config c;
    vvenc_config_default( &c );
    if( c.m_fgaMaxTempDepth != 0 )
    {
      result = -1;
    }
    fillEncoderParameters( c, false );
    c.m_fga             = 2;
    c.m_RCTargetBitrate = t.targetBitrate;   // with one pass (the default) the look-ahead is on
    c.m_fgaMaxTempDepth = t.maxTempDepth;
    if( ( 0 == vvenc_check_config( enc, &c ) ) != t.valid )
    {
      result = -1;
    }
  }
  vvenc_encoder_close( enc );
  return result;
}

int testfunc( const std::string& w, int (*funcCallingOrder)(void), const bool expectedFail = false )
{
  const int numFails = g_numFails;

  try
  {
    // initialize the encoder
    TESTT( expectedFail == (0 == funcCallingOrder()),  "\n" << w << " expected " << (expectedFail ? "failure" : "success"));
  }
  catch(...)
  {
    ERROR("\nCaught Exception " << w << " expected " << (expectedFail ? "failure" : "success")); //fail due to exception 
  }

  return (numFails == g_numFails) ? 0 : 1;
}

int callingOrderInvalidUninit()
{
  vvencEncoder *enc = nullptr;
  if( 0 != vvenc_encoder_close( enc ))
  {
    return -1;
  }
  return 0;
}

int callingOrderInitNoUninit()
{
  vvenc_config vvencParams;
  vvenc_config_default( &vvencParams );

  fillEncoderParameters( vvencParams, true );

  vvencEncoder *enc = vvenc_encoder_create();
  if( nullptr == enc )
  {
    return -1;
  }

  if( 0 != vvenc_encoder_open( enc, &vvencParams ) )
  {
    vvenc_encoder_close( enc );
    return -1;
  }

  vvenc_encoder_close( enc );
  return 0;
}

int callingOrderInitTwice()
{
  vvenc_config vvencParams;
  vvenc_config_default( &vvencParams );

  fillEncoderParameters( vvencParams );

  vvencEncoder *enc = vvenc_encoder_create();
  if( nullptr == enc )
  {
    return -1;
  }

  if( 0 != vvenc_encoder_open( enc, &vvencParams ) )
  {
    vvenc_encoder_close( enc );
    return -1;
  }

  if( 0 != vvenc_encoder_open( enc, &vvencParams ) )
  {
    vvenc_encoder_close( enc );
    return -1;
  }

  vvenc_encoder_close( enc );

  return 0;
}

int callingOrderNoInit()
{
  vvenc_config vvencParams;
  vvenc_config_default( &vvencParams );

  fillEncoderParameters( vvencParams );

  vvencAccessUnit* AU = vvenc_accessUnit_alloc();
  vvenc_accessUnit_alloc_payload( AU, vvencParams.m_SourceWidth*vvencParams.m_SourceHeight );

  vvencEncoder *enc = vvenc_encoder_create();
  if( nullptr == enc )
  {
    return -1;
  }

  vvencYUVBuffer* pcYuvPicture = vvenc_YUVBuffer_alloc();
  vvenc_YUVBuffer_alloc_buffer( pcYuvPicture, vvencParams.m_internChromaFormat, vvencParams.m_SourceWidth, vvencParams.m_SourceHeight );

  bool encodeDone = false;
  if( 0 != vvenc_encode( enc, pcYuvPicture, AU, &encodeDone))
  {
    goto fail;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  vvenc_encoder_close( enc );
  return 0;

fail:
  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  vvenc_encoder_close( enc );
  return -1;
}

int callingOrderRegular()
{
  vvenc_config vvencParams;
  vvenc_config_default( &vvencParams );

  fillEncoderParameters( vvencParams );

  vvencEncoder *enc = vvenc_encoder_create();
  if( nullptr == enc )
  {
    return -1;
  }

  if( 0 != vvenc_encoder_open( enc, &vvencParams ) )
  {
    vvenc_encoder_close( enc );
    return -1;
  }

  vvencAccessUnit* AU = vvenc_accessUnit_alloc();
  vvenc_accessUnit_alloc_payload( AU, vvencParams.m_SourceWidth*vvencParams.m_SourceHeight );

  vvencYUVBuffer* pcYuvPicture = vvenc_YUVBuffer_alloc();
  vvenc_YUVBuffer_alloc_buffer( pcYuvPicture, vvencParams.m_internChromaFormat, vvencParams.m_SourceWidth, vvencParams.m_SourceHeight );

  fillInputPic( pcYuvPicture );

  bool encodeDone = false;
  if( 0 != vvenc_encode( enc, pcYuvPicture, AU, &encodeDone ))
  {
    goto fail;
  }

  while( ! encodeDone )
  {
    vvencYUVBuffer* pcYUVBufferFlush = nullptr;
    if( 0 != vvenc_encode( enc, pcYUVBufferFlush, AU, &encodeDone ))
    {
      goto fail;
    }
  }

  if( !encodeDone )
  {
    goto fail;
  }

  if( 0 != vvenc_encoder_close( enc ) )
  {
    goto fail;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  return 0;

fail:
  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  return -1;
}

int callingOrderNotRegular()
{
  vvenc_config vvencParams;
  vvenc_config_default( &vvencParams );

  fillEncoderParameters( vvencParams );

  vvencEncoder *enc = vvenc_encoder_create();
  if( nullptr == enc )
  {
    return -1;
  }

  if( 0 != vvenc_encoder_open( enc, &vvencParams ) )
  {
    vvenc_encoder_close( enc );
    return -1;
  }

  vvencAccessUnit* AU = vvenc_accessUnit_alloc();
  vvenc_accessUnit_alloc_payload( AU, vvencParams.m_SourceWidth*vvencParams.m_SourceHeight );

  vvencYUVBuffer* pcYuvPicture = vvenc_YUVBuffer_alloc();
  vvenc_YUVBuffer_alloc_buffer( pcYuvPicture, vvencParams.m_internChromaFormat, vvencParams.m_SourceWidth, vvencParams.m_SourceHeight );
  fillInputPic( pcYuvPicture );

  bool encodeDone = false;
  vvencYUVBuffer* pcYUVBufferFlush = nullptr;

  if( 0 != vvenc_encode( enc, pcYuvPicture, AU, &encodeDone ))
  {
    goto fail;
  }

  if( 0 != vvenc_encode( enc, pcYUVBufferFlush, AU, &encodeDone ))
  {
    goto fail;
  }

  if( 0 != vvenc_encode( enc, pcYuvPicture, AU, &encodeDone ))
  {
    goto fail;
  }

  if( 0 != vvenc_encoder_close( enc ) )
  {
    goto fail;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  return 0;

fail:
  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  vvenc_encoder_close( enc );
  return -1;
}

int callingOrderRegularInitPass()
{
  vvenc_config vvencParams;
  vvenc_config_default( &vvencParams );

  fillEncoderParameters( vvencParams );

  vvencEncoder *enc = vvenc_encoder_create();
  if( nullptr == enc )
  {
    return -1;
  }

  if( 0 != vvenc_encoder_open( enc, &vvencParams ) )
  {
    vvenc_encoder_close( enc );
    return -1;
  }

  vvencAccessUnit* AU = vvenc_accessUnit_alloc();
  vvenc_accessUnit_alloc_payload( AU, vvencParams.m_SourceWidth*vvencParams.m_SourceHeight );

  vvencYUVBuffer *pcYuvPicture = vvenc_YUVBuffer_alloc();
  vvenc_YUVBuffer_alloc_buffer( pcYuvPicture, vvencParams.m_internChromaFormat, vvencParams.m_SourceWidth, vvencParams.m_SourceHeight );

  fillInputPic( pcYuvPicture );
  bool encodeDone = false;

  if( 0 != vvenc_init_pass( enc, 0, nullptr ) )
  {
    goto fail;
  }
  if( 0 != vvenc_encode( enc, pcYuvPicture, AU, &encodeDone ))
  {
    goto fail;
  }
  if( 0 != vvenc_encoder_close( enc ) )
  {
    goto fail;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  return 0;

fail:
  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  return -1;
}

int callingOrderRegularInit2Pass()
{
  vvenc_config vvencParams;
  vvenc_config_default( &vvencParams );

  vvencParams.m_RCNumPasses = 2;
  vvencParams.m_RCTargetBitrate = 500000;

  fillEncoderParameters( vvencParams );

  vvencEncoder *enc = vvenc_encoder_create();
  if( nullptr == enc )
  {
    return -1;
  }

  if( 0 != vvenc_encoder_open( enc, &vvencParams ) )
  {
    vvenc_encoder_close( enc );
    return -1;
  }

  vvencAccessUnit* AU = vvenc_accessUnit_alloc();
  vvenc_accessUnit_alloc_payload( AU, vvencParams.m_SourceWidth*vvencParams.m_SourceHeight );

  vvencYUVBuffer *pcYuvPicture = vvenc_YUVBuffer_alloc();
  vvenc_YUVBuffer_alloc_buffer( pcYuvPicture, vvencParams.m_internChromaFormat, vvencParams.m_SourceWidth, vvencParams.m_SourceHeight );
  fillInputPic( pcYuvPicture );

  if( 0 != vvenc_init_pass( enc, 0, nullptr ) )
  {
    vvenc_YUVBuffer_free( pcYuvPicture, true );
    return -1;
  }

  bool encodeDone = false;
  if( 0 != vvenc_encode( enc, pcYuvPicture, AU, &encodeDone ))
  {
    goto fail;
  }

  while( ! encodeDone )
  {
    if( 0 != vvenc_encode( enc, nullptr, AU, &encodeDone ))
    {
      goto fail;
    }
  }

  if( 0 != vvenc_init_pass( enc, 1, nullptr ) )
  {
    goto fail;
  }

  if( 0 != vvenc_encode( enc, pcYuvPicture, AU, &encodeDone))
  {
    goto fail;
  }

  while( ! encodeDone )
  {
    if( 0 != vvenc_encode( enc, nullptr, AU, &encodeDone ))
    {
      goto fail;
    }
  }

  if( 0 != vvenc_encoder_close( enc ))
  {
    goto fail;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  return 0;

fail:
  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  return -1;
}


int checkSDKDefaultBehaviourRC()
{
  vvenc_config vvencParams;
  defaultSDKInit( vvencParams,  500000 );
  vvencParams.m_internChromaFormat = VVENC_CHROMA_420;
  vvencParams.m_RCNumPasses = 1;

  vvencEncoder *enc = vvenc_encoder_create();
  if( nullptr == enc )
  {
    return -1;
  }

  if( 0 != vvenc_encoder_open( enc, &vvencParams ) )
  {
    vvenc_encoder_close( enc );
    return -1;
  }

  vvencAccessUnit* AU = vvenc_accessUnit_alloc();
  vvenc_accessUnit_alloc_payload( AU, vvencParams.m_SourceWidth*vvencParams.m_SourceHeight );

  vvencYUVBuffer *pcYuvPicture = vvenc_YUVBuffer_alloc();
  vvenc_YUVBuffer_alloc_buffer( pcYuvPicture, vvencParams.m_internChromaFormat, vvencParams.m_SourceWidth, vvencParams.m_SourceHeight );
  fillInputPic( pcYuvPicture );

  int validAUs = 0;

  bool encodeDone = false;
  if( 0 != vvenc_encode( enc, pcYuvPicture, AU, &encodeDone ))
  {
    goto fail;
  }

  if( AU && AU->payloadUsedSize > 0 )
  {
    validAUs++;
  }

  while ( !encodeDone )
  {
    if( 0 != vvenc_encode( enc, nullptr, AU, &encodeDone ))
    {
      goto fail;
    }

    if( AU && AU->payloadUsedSize > 0 )
    {
      validAUs++;
    }
  }

  if( 0 != vvenc_encoder_close( enc ))
  {
    goto fail;
  }


  if( validAUs != 1 )
  {
    goto fail;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  return 0;

fail:
  vvenc_YUVBuffer_free( pcYuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  return -1;
}

int checkSDKHdrChromaQpMappingTables()
{
  // the chroma QP mapping tables signalled in the SPS must pass through the configured QpInVal/QpOutVal points
  vvenc_config c;
  vvenc_init_default( &c, 1920, 1080, 50, VVENC_RC_OFF, VVENC_AUTO_QP, vvencPresetMode::VVENC_MEDIUM );
  c.m_HdrMode = VVENC_HDR_PQ;   // separate tables for Cb, Cr and joint Cb-Cr

  if( vvenc_init_config_parameter( &c ) )
  {
    return -1;
  }

  const vvencChromaQpMappingTableParams& tables = c.m_chromaQpMappingTableParams;
  const int* qpInVals [ 3 ] = { c.m_qpInValsCb,  c.m_qpInValsCr,  c.m_qpInValsCbCr  };
  const int* qpOutVals[ 3 ] = { c.m_qpOutValsCb, c.m_qpOutValsCr, c.m_qpOutValsCbCr };

  if( tables.m_numQpTables != 3 )
  {
    return -1;
  }

  for( int t = 0; t < tables.m_numQpTables; t++ )
  {
    int qpIn  = tables.m_qpTableStartMinus26[ t ] + 26;
    int qpOut = qpIn;
    for( int i = 0; i <= tables.m_numPtsInCQPTableMinus1[ t ]; i++ )
    {
      qpIn  += tables.m_deltaQpInValMinus1[ t ][ i ] + 1;
      qpOut += tables.m_deltaQpOutVal[ t ][ i ];
      if( qpIn != qpInVals[ t ][ i + 1 ] || qpOut != qpOutVals[ t ][ i + 1 ] )
      {
        return -1;
      }
    }
  }

  return 0;
}

template<size_t N>
static void setQpVals( int* dst, const int (&vals)[N] )
{
  static_assert( N <= VVENC_MAX_QP_VALS_CHROMA, "too many QP vals" );
  for( int i = 0; i < VVENC_MAX_QP_VALS_CHROMA; i++ )
  {
    dst[ i ] = i < (int)N ? vals[ i ] : 0;
  }
}

static bool isIdentityAt( const vvencChromaQpMappingTableParams& t, int qp )
{
  return t.m_qpTableStartMinus26[ 0 ] == qp - 26 && t.m_numPtsInCQPTableMinus1[ 0 ] == 0
      && t.m_deltaQpInValMinus1[ 0 ][ 0 ] == 0   && t.m_deltaQpOutVal[ 0 ][ 0 ] == 1;
}

int checkSDKChromaQpMappingLastPointOutOfRange()
{
  vvenc_config c;
  vvenc_init_default( &c, 1920, 1080, 50, VVENC_RC_OFF, VVENC_AUTO_QP, vvencPresetMode::VVENC_MEDIUM );
  setQpVals( c.m_qpInValsCb,  { 17, 64 } );
  setQpVals( c.m_qpOutValsCb, { 17, 64 } );
  if( vvenc_init_config_parameter( &c ) )
  {
    return -1;
  }
  return 0;
}

int checkSDKChromaQpMappingSinglePoint()
{
  vvenc_config c;
  vvenc_init_default( &c, 1920, 1080, 50, VVENC_RC_OFF, VVENC_AUTO_QP, vvencPresetMode::VVENC_MEDIUM );
  setQpVals( c.m_qpInValsCb,  { 30 } );
  setQpVals( c.m_qpOutValsCb, { 30 } );
  if( vvenc_init_config_parameter( &c ) )
  {
    return -1;
  }
  return isIdentityAt( c.m_chromaQpMappingTableParams, 30 ) ? 0 : -1;
}

int checkSDKChromaQpMappingLengthMismatch()
{
  vvenc_config c;
  vvenc_init_default( &c, 1920, 1080, 50, VVENC_RC_OFF, VVENC_AUTO_QP, vvencPresetMode::VVENC_MEDIUM );
  setQpVals( c.m_qpInValsCb,  { 17, 22, 34 } );
  setQpVals( c.m_qpOutValsCb, { 17, 23 } );
  if( vvenc_init_config_parameter( &c ) )
  {
    return -1;
  }
  return 0;
}

int checkSDKStringApiDefault()
{
  vvenc_config c;
  vvenc_init_default( &c, 176,144,60, 500000, VVENC_AUTO_QP, vvencPresetMode::VVENC_MEDIUM );

  std::vector <std::tuple<std::string, std::string>> settings;
  settings.push_back(std::make_tuple( VVENC_OPT_SIZE,         "176x144") );
  settings.push_back(std::make_tuple( VVENC_OPT_WIDTH,        "176") );
  settings.push_back(std::make_tuple( VVENC_OPT_HEIGHT,       "144") );
  settings.push_back(std::make_tuple( VVENC_OPT_FRAMERATE,    "60") );
  settings.push_back(std::make_tuple( VVENC_OPT_FRAMESCALE,   "1") );
  settings.push_back(std::make_tuple( VVENC_OPT_FPS,          "60/1") );
  settings.push_back(std::make_tuple( VVENC_OPT_TICKSPERSEC,  "900000 ") ); // trailing whitespace is fine
  settings.push_back(std::make_tuple( VVENC_OPT_INPUTBITDEPTH,"10") );
  settings.push_back(std::make_tuple( VVENC_OPT_FRAMES,       "2") );
  settings.push_back(std::make_tuple( VVENC_OPT_PRESET,       "medium") );
  settings.push_back(std::make_tuple( VVENC_OPT_THREADS,      "1") );
  settings.push_back(std::make_tuple( VVENC_OPT_BITRATE,      "1000000") );
  settings.push_back(std::make_tuple( VVENC_OPT_BITRATE,      "1M") );
  settings.push_back(std::make_tuple( VVENC_OPT_BITRATE,      "1.5Mbps") );
  settings.push_back(std::make_tuple( VVENC_OPT_BITRATE,      "1000k") );
  settings.push_back(std::make_tuple( VVENC_OPT_BITRATE,      "1500.5kbps") );

  settings.push_back(std::make_tuple( VVENC_OPT_QP,           "32") );
  settings.push_back(std::make_tuple( VVENC_OPT_TILES,        "1x0") );
  settings.push_back(std::make_tuple( VVENC_OPT_VERBOSITY,    "verbose") );

  settings.push_back(std::make_tuple( VVENC_OPT_PROFILE,      "auto") );
  settings.push_back(std::make_tuple( VVENC_OPT_LEVEL,        "auto") );
  settings.push_back(std::make_tuple( VVENC_OPT_TIER,         "main") );

  settings.push_back(std::make_tuple( VVENC_OPT_INTRAPERIOD,         "0") );
  settings.push_back(std::make_tuple( VVENC_OPT_REFRESHDSEC,         "1") );
  settings.push_back(std::make_tuple( VVENC_OPT_DECODINGREFRESHTYPE, "cra") );
  settings.push_back(std::make_tuple( VVENC_OPT_GOPSIZE,              "32") );

  settings.push_back(std::make_tuple( VVENC_OPT_QPA,              "off") );
  settings.push_back(std::make_tuple( VVENC_OPT_RCPASSES,         "2") );
  settings.push_back(std::make_tuple( VVENC_OPT_RCPASS,           "1") );
  settings.push_back(std::make_tuple( VVENC_OPT_INTERNALBITDEPTH, "10") );
  settings.push_back(std::make_tuple( VVENC_OPT_HDR,              "off") );
  settings.push_back(std::make_tuple( VVENC_OPT_SEGMENT,          "off") );

  for( auto & d : settings )
  {
    std::string key = std::get<0>(d);
    std::string value = std::get<1>(d);
    int parse_ret = vvenc_set_param( &c, key.c_str(), value.c_str() );
    switch (parse_ret)
    {
      case VVENC_PARAM_BAD_NAME:
        return -1;
      case VVENC_PARAM_BAD_VALUE:
        return -1;
      default:
        break;
    }
  }

  if( vvenc_init_config_parameter( &c ) )
  {
    return -1;
  }

  return 0;
}

int checkSDKStringApiFractionalQP()
{
  vvenc_config c;
  vvenc_init_default( &c, 176,144,60, 0, 32, vvencPresetMode::VVENC_FASTER );

  if( vvenc_set_param( &c, VVENC_OPT_QP, "27.5" ) != 0 || c.m_QP != 27 || c.m_QPFractionVal != 128 )
  {
    return -1;
  }
  if( vvenc_set_param( &c, VVENC_OPT_QP, "28" ) != 0 || c.m_QP != 28 || c.m_QPFractionVal != 0 )
  {
    return -1;
  }
  // a fraction that rounds up to 256/256 becomes the next integer QP
  if( vvenc_set_param( &c, VVENC_OPT_QP, "27.999" ) != 0 || c.m_QP != 28 || c.m_QPFractionVal != 0 )
  {
    return -1;
  }
  // a negative QP with a fraction would collide with VVENC_AUTO_QP and is rejected
  if( vvenc_set_param( &c, VVENC_OPT_QP, "-0.5" ) == 0 )
  {
    return -1;
  }
  return 0;
}

int checkSDKStringApiPreset()
{
  // the preset key gives the same configuration as passing that preset to vvenc_init_default
  vvenc_config c, ref;
  vvenc_init_default( &c,   176,144,60, 0, 32, vvencPresetMode::VVENC_MEDIUM );
  vvenc_init_default( &ref, 176,144,60, 0, 32, vvencPresetMode::VVENC_SLOWER );

  if( vvenc_set_param( &c, VVENC_OPT_PRESET, "slower" ) != 0 )
  {
    return -1;
  }
  if( vvenc_set_param( &c, VVENC_OPT_PRESET, "nopreset" ) != VVENC_PARAM_BAD_VALUE )
  {
    return -1;
  }
  if( vvenc_set_param( &c, VVENC_OPT_PRESET, "none" ) != VVENC_PARAM_BAD_VALUE )
  {
    return -1;
  }
  if( vvenc_init_config_parameter( &c ) || vvenc_init_config_parameter( &ref ) )
  {
    return -1;
  }

  // vvenc_get_config_as_string returns a shared buffer: copy each result before the next call
  std::string cfgString    = vvenc_get_config_as_string( &c,   VVENC_DETAILS );
  const std::string refCfgString = vvenc_get_config_as_string( &ref, VVENC_DETAILS );
  if( cfgString != refCfgString )
  {
    return -1;
  }

  // the same through vvenc_set_param_list, which applies the preset in place of its option
  vvenc_init_default( &c, 176,144,60, 0, 32, vvencPresetMode::VVENC_MEDIUM );
  const char* argv[] = { "--preset", "slower" };
  if( vvenc_set_param_list( &c, 2, (char**)argv ) != 0 || vvenc_init_config_parameter( &c ) )
  {
    return -1;
  }
  cfgString = vvenc_get_config_as_string( &c, VVENC_DETAILS );
  return cfgString == refCfgString ? 0 : -1;
}

int checkSDKStringApiTune()
{
  // a preset set after the tune gives the same configuration as the preset set first: the tune's settings of the
  // preset's tools are applied again, and an option given after the tune keeps its value
  vvenc_config c, ref;
  vvenc_init_default( &c,   176,144,60, 0, 32, vvencPresetMode::VVENC_MEDIUM );
  vvenc_init_default( &ref, 176,144,60, 0, 32, vvencPresetMode::VVENC_FAST );

  if( vvenc_set_param( &c, "tune", "grain" ) || vvenc_set_param( &c, "ac-bias", "2" ) || vvenc_set_param( &c, VVENC_OPT_PRESET, "fast" )
      || vvenc_set_param( &ref, "tune", "grain" ) || vvenc_set_param( &ref, "ac-bias", "2" ) )
  {
    return -1;
  }
  if( c.m_acBiasVal != VVENC_SET_AC_BIAS( 2.0 ) || c.m_DepQuantEnabled || vvenc_set_param( &c, "tune", "cinema" ) == 0 )
  {
    return -1;
  }
  if( vvenc_init_config_parameter( &c ) || vvenc_init_config_parameter( &ref ) )
  {
    return -1;
  }

  // vvenc_get_config_as_string returns a shared buffer: copy each result before the next call
  const std::string cfgString    = vvenc_get_config_as_string( &c,   VVENC_DETAILS );
  const std::string refCfgString = vvenc_get_config_as_string( &ref, VVENC_DETAILS );
  return cfgString == refCfgString ? 0 : -1;
}

int checkSDKStringApiInvalid()
{
  vvenc_config c;
  vvenc_init_default( &c, 176,144,60, 500000, VVENC_AUTO_QP, vvencPresetMode::VVENC_MEDIUM );

  std::vector <std::tuple<std::string, std::string>> settings;
  settings.push_back(std::make_tuple( VVENC_OPT_SIZE,         "176t144") );
  settings.push_back(std::make_tuple( VVENC_OPT_PRESET,       "MED") );
  settings.push_back(std::make_tuple( VVENC_OPT_BITRATE,      "1apple") );
  settings.push_back(std::make_tuple( VVENC_OPT_BITRATE,      "1;5M") );
  settings.push_back(std::make_tuple( VVENC_OPT_BITRATE,      "1m") );
  settings.push_back(std::make_tuple( VVENC_OPT_BITRATE,      "1K") );
  // characters after a valid value: an error, not the leading value
  settings.push_back(std::make_tuple( VVENC_OPT_BITRATE,      "1M5") );
  settings.push_back(std::make_tuple( VVENC_OPT_INTRAPERIOD,  "32x") );
  settings.push_back(std::make_tuple( VVENC_OPT_SIZE,         "176x144y") );
  settings.push_back(std::make_tuple( VVENC_OPT_FPS,          "23.976") );
  settings.push_back(std::make_tuple( "BIM",                  "1,CuTreePicStrength 2") ); // what --additional BIM=1,CuTreePicStrength=2 passes

  int ret=0;

  for( auto & d : settings )
  {
    std::string key = std::get<0>(d);
    std::string value = std::get<1>(d);
    int parse_ret = vvenc_set_param( &c, key.c_str(), value.c_str() );
    switch (parse_ret)
    {
      case VVENC_PARAM_BAD_NAME:
        ret = -1;
        break;
      case VVENC_PARAM_BAD_VALUE:
        ret = -1;
        break;
      default:
        return 0; // expecting an error - if no error something went wrong
        break;
    }
  }

  if( vvenc_init_config_parameter( &c ) )
  {
    return -1;
  }

  return ret;
}

int checkSDKStringApiNoValue()
{
  // a missing value switches a boolean option on and is rejected for all other options
  vvenc_config c;
  vvenc_init_default( &c, 176,144,60, 500000, VVENC_AUTO_QP, vvencPresetMode::VVENC_MEDIUM );
  c.m_alf = false;

  if( 0 != vvenc_set_param( &c, "alf", nullptr ) || !c.m_alf )
  {
    return -1;
  }

  if( VVENC_PARAM_BAD_VALUE != vvenc_set_param( &c, VVENC_OPT_QP, nullptr ) )
  {
    return -1;
  }

  return 0;
}

// fillFrame, when given, fills each input picture by its frame number; otherwise every picture is flat.
static int runEncoder( vvenc_config& c, uint64_t framesToEncode, bool emulateMissingFrames = false,
                       void ( *fillFrame )( vvencYUVBuffer& yuv, uint64_t frame ) = nullptr )
{
  int64_t ctsDiff   = (c.m_TicksPerSecond > 0) ? (int64_t)c.m_TicksPerSecond * (int64_t)c.m_FrameScale / (int64_t)c.m_FrameRate : 1;  // expected cts diff between frames
  int64_t ctsOffset = (c.m_TicksPerSecond > 0) ? (int64_t)c.m_TicksPerSecond : (int64_t)c.m_FrameRate  / (int64_t)c.m_FrameScale;     // start with offset 1sec, to generate  cts/dts > 0
  //std::cout << "test framerate " << c.m_FrameRate << "/" << c.m_FrameScale << " TicksPerSecond  " << c.m_TicksPerSecond << " ctsDiff " << ctsDiff << " framesToEncode " << framesToEncode  << std::endl;
  vvencEncoder *enc = vvenc_encoder_create();
  if( nullptr == enc )
    return -1;

  if( 0 != vvenc_encoder_open( enc, &c ) )
  {
    vvenc_encoder_close( enc );
    return -1;
  }

  vvencAccessUnit* AU = vvenc_accessUnit_alloc();
  vvenc_accessUnit_alloc_payload( AU, c.m_SourceWidth*c.m_SourceHeight );

  vvencYUVBuffer *yuvPicture = vvenc_YUVBuffer_alloc();
  vvenc_YUVBuffer_alloc_buffer( yuvPicture, c.m_internChromaFormat, c.m_SourceWidth, c.m_SourceHeight );
  fillInputPic( yuvPicture );

  int64_t  lastDts          = 0;
  uint64_t auCount          = 0;
  bool     eof              = false;
  bool     encodeDone       = false;
  uint64_t framesRcvd       = 0;
  uint64_t numMissingFrames = emulateMissingFrames ? 10 : 0;

#if VVENC_USE_UNSTABLE_API
  std::unordered_set<uint64_t> userDataSet;
#endif

  while( !eof || !encodeDone )
  {
    vvencYUVBuffer* inputPtr = nullptr;
    if ( ! eof )
    {
      inputPtr             = yuvPicture;
      if( fillFrame )
      {
        fillFrame( *yuvPicture, framesRcvd );
      }
      yuvPicture->cts     = (c.m_TicksPerSecond > 0) ? (ctsOffset + (framesRcvd * c.m_TicksPerSecond * c.m_FrameScale / c.m_FrameRate)) : (ctsOffset + framesRcvd);
      yuvPicture->ctsValid = true;
#if VVENC_USE_UNSTABLE_API
      yuvPicture->userData = new uint64_t(framesRcvd);
#endif
      framesRcvd++;

      if( emulateMissingFrames && framesRcvd == framesToEncode>>1 )
      {
        framesRcvd+=numMissingFrames; // emulate missing pictures
      }
    }

    if( 0 != vvenc_encode( enc, inputPtr, AU, &encodeDone ))
    {
      goto fail;
    }

    if( AU && AU->payloadUsedSize > 0 )
    {
      auCount++;
      if ( !AU->ctsValid || !AU->dtsValid )
      {
        goto fail;
      } 
      //std::cout << " AU dts " << AU->dts << " lastDts " << lastDts  << " diff " << AU->dts - lastDts << std::endl;
      if ( lastDts > 0 && (AU->dts != lastDts + ctsDiff || AU->dts <= lastDts) )
      {
        if ( AU->dts <= lastDts ){
          //std::cout << " AU dts " << AU->dts << " <= " << lastDts << " - dts must always increase" << std::endl;
          goto fail;
        }else if (!emulateMissingFrames){
          //std::cout << " AU dts " << AU->dts << " but expecting " << lastDts + ctsDiff << " lastDts " << lastDts << std::endl;
          goto fail;
        }
      }
      lastDts = AU->dts;
#if VVENC_USE_UNSTABLE_API
      uint64_t* userData = static_cast<uint64_t*>(AU->userData);
      userDataSet.insert( *userData );
      delete userData;
#endif
    }

    if ( auCount > 0 && (!AU || ( AU &&  AU->payloadUsedSize == 0 )) )
    {
      //std::cout << " no valid AU received. encoder must always return an AU" << std::endl;
      goto fail;
    }

    if( framesRcvd >= (framesToEncode+numMissingFrames) )
    {
      eof = true;
    }
  }

  if( auCount != framesToEncode )
  {
    //std::cout << "expecting " << framesToEncode << " au, but only encoded " << auCount << std::endl;
    goto fail;
  }

#if VVENC_USE_UNSTABLE_API
  if (userDataSet.size() != framesToEncode)
  {
    //std::cout << "expecting " << framesToEncode << " unique user data values, but got " << userDataSet.size() << std::endl;
    goto fail;
  }
#endif

  vvenc_YUVBuffer_free( yuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  vvenc_encoder_close( enc );
  return 0;

fail:
  vvenc_YUVBuffer_free( yuvPicture, true );
  vvenc_accessUnit_free( AU, true );
  vvenc_encoder_close( enc );
  return -1;
}

int checkTimestampsDefault()
{
  std::vector <std::tuple<int,int>> framerates;
  framerates.push_back(std::make_tuple( 25,1) );
  framerates.push_back(std::make_tuple( 30,1) );
  framerates.push_back(std::make_tuple( 50,1) );
  framerates.push_back(std::make_tuple( 60,1) );
  framerates.push_back(std::make_tuple( 120,1) );

  std::vector <int> tickspersecVec;
  tickspersecVec.push_back(90000);
  tickspersecVec.push_back(-1);

  for( auto & tickspersec : tickspersecVec )
  {
    for( auto & fps : framerates )
    {
      vvenc_config c;
      vvenc_init_default( &c, 176,144, 60, VVENC_RC_OFF, 55, vvencPresetMode::VVENC_FASTER );
      c.m_internChromaFormat = VVENC_CHROMA_420;

      c.m_FrameRate  = std::get<0>(fps);
      c.m_FrameScale = std::get<1>(fps);
      c.m_TicksPerSecond = tickspersec;
      uint64_t frames= c.m_FrameRate/c.m_FrameScale * 2;

      if( 0 != runEncoder(c,frames) )
      {
        return -1;
      }
    }
  }

  framerates.clear();
  tickspersecVec.clear();
  framerates.push_back(std::make_tuple( 25,1) );
  framerates.push_back(std::make_tuple( 30,1) );
  framerates.push_back(std::make_tuple( 50,1) );
  framerates.push_back(std::make_tuple( 60,1) );
  framerates.push_back(std::make_tuple( 120,1) );
  framerates.push_back(std::make_tuple( 25000,1001) );
  framerates.push_back(std::make_tuple( 30000,1001) );
  framerates.push_back(std::make_tuple( 60000,1001) );
  framerates.push_back(std::make_tuple( 120000,1001) );

  tickspersecVec.push_back(27000000);
  tickspersecVec.push_back(-1);

  for( auto & tickspersec : tickspersecVec )
  {
    for( auto & fps : framerates )
    {
      vvenc_config c;
      vvenc_init_default( &c, 176,144, 60, VVENC_RC_OFF, 55, vvencPresetMode::VVENC_FASTER );
      c.m_internChromaFormat = VVENC_CHROMA_420;
      c.m_FrameRate  = std::get<0>(fps);
      c.m_FrameScale = std::get<1>(fps);
      c.m_TicksPerSecond = tickspersec;
      uint64_t frames= c.m_FrameRate/c.m_FrameScale * 2;

      if( 0 != runEncoder(c,frames) )
      {
        return -1;
      }
    }
  }

  return 0;
}

int checkTimestampsInvalid()
{
  std::vector <std::tuple<int,int>> framerates;
  framerates.push_back(std::make_tuple( 60000,1001) );

  std::vector <int> tickspersecVec;
  tickspersecVec.push_back(90000);

  for( auto & tickspersec : tickspersecVec )
  {
    for( auto & fps : framerates )
    {
      vvenc_config c;
      vvenc_init_default( &c, 176,144, 60, VVENC_RC_OFF, 55, vvencPresetMode::VVENC_FASTER );
      c.m_internChromaFormat = VVENC_CHROMA_420;

      c.m_FrameRate  = std::get<0>(fps);
      c.m_FrameScale = std::get<1>(fps);
      c.m_TicksPerSecond = tickspersec;
      uint64_t frames= c.m_FrameRate/c.m_FrameScale * 2;

      if( 0 != runEncoder(c,frames) )
      {
        return -1;
      }
    }
  }

  return 0;
}

int checkDtsDefault()
{
  std::vector <int> tickspersecVec;
  tickspersecVec.push_back(90000);
  tickspersecVec.push_back(-1);

  for( auto & tickspersec : tickspersecVec )
  {
      vvenc_config c;
      vvenc_init_default( &c, 176,144, 60, VVENC_RC_OFF, 55, vvencPresetMode::VVENC_FASTER );
      c.m_internChromaFormat = VVENC_CHROMA_420;

      c.m_FrameRate  = 50;
      c.m_FrameScale = 1;
      c.m_TicksPerSecond = tickspersec;
      uint64_t frames= c.m_FrameRate/c.m_FrameScale * 2;

      if( 0 != runEncoder(c,frames, true) )
      {
        return -1;
      }
  }
  return 0;
}

int testLibCallingOrder()
{
  testfunc( "callingOrderInvalidUninit",    &callingOrderInvalidUninit,    true  );
  testfunc( "callingOrderInitNoUninit",     &callingOrderInitNoUninit            ); // not calling uninit seems to be valid
  testfunc( "callingOrderInitTwice",        &callingOrderInitTwice,        true  );
  testfunc( "callingOrderNoInit",           &callingOrderNoInit,           true  );
  testfunc( "callingOrderRegular",          &callingOrderRegular,          false );
  testfunc( "callingOrderRegularInitPass",  &callingOrderRegularInitPass,  false );
  testfunc( "callingOrderRegularInit2Pass", &callingOrderRegularInit2Pass, false );

  testfunc( "callingOrderNotRegular",       &callingOrderNotRegular,       true );

  return 0;
}

int testSDKDefaultBehaviour()
{
  testfunc( "checkSDKDefaultBehaviourRC", &checkSDKDefaultBehaviourRC, false );
  testfunc( "checkFgaMaxTempDepth", &checkFgaMaxTempDepth, false );
  testfunc( "checkSDKHdrChromaQpMappingTables", &checkSDKHdrChromaQpMappingTables, false );
  testfunc( "checkSDKChromaQpMappingLastPointOutOfRange", &checkSDKChromaQpMappingLastPointOutOfRange, true  );
  testfunc( "checkSDKChromaQpMappingSinglePoint",         &checkSDKChromaQpMappingSinglePoint,         false );
  testfunc( "checkSDKChromaQpMappingLengthMismatch",      &checkSDKChromaQpMappingLengthMismatch,      true  );
  return 0;
}


int testStringApiInterface()
{
  testfunc( "checkSDKStringApiDefault", &checkSDKStringApiDefault, false );
  testfunc( "checkSDKStringApiFractionalQP", &checkSDKStringApiFractionalQP, false );
  testfunc( "checkSDKStringApiPreset", &checkSDKStringApiPreset, false );
  testfunc( "checkSDKStringApiTune", &checkSDKStringApiTune, false );
  testfunc( "checkSDKStringApiInvalid", &checkSDKStringApiInvalid, true );
  testfunc( "checkSDKStringApiNoValue", &checkSDKStringApiNoValue, false );

  return 0;
}

// CU-tree passes its pictures on a GOP at a time; the encoder must still finish and return an access unit for every
// call after the first one, with and without threads, also when the intra period cuts GOPs short (24 at 24 fps, the
// default intra period of one second).
int checkCuTreeAccessUnits()
{
  for( int numThreads : { 0, 4 } )
  {
    for( int gopSize : { 16, 32 } )
    {
      vvenc_config c;
      vvenc_config_default( &c );
      fillEncoderParameters( c, false );
      c.m_numThreads             = numThreads;
      c.m_GOPSize                = gopSize;
      c.m_FrameRate              = 24;
      c.m_IntraPeriod            = 24;
      c.m_blockImportanceMapping = 1;   // CU-tree
      vvenc_init_config_parameter( &c );
      if( 0 != runEncoder( c, 100 ) )
      {
        return -1;
      }
    }
  }
  return 0;
}

// A new shot every 4 pictures, alternating between a luma ramp and a high-contrast checkerboard (8-bit samples), so
// that every switch is a scene cut.
static void fillCutEvery4Frames( vvencYUVBuffer& yuv, uint64_t frame )
{
  const bool checkerboard = ( frame / 4 ) % 2 == 1;
  for( int n = 0; n < VVENC_MAX_NUM_COMP; n++ )
  {
    const vvencYUVPlane& plane = yuv.planes[ n ];
    for( int y = 0; y < plane.height; y++ )
    {
      for( int x = 0; x < plane.width; x++ )
      {
        const int luma = checkerboard ? ( ( ( ( x >> 3 ) + ( y >> 3 ) ) & 1 ) ? 200 : 40 ) : 16 + x * 219 / plane.width;
        plane.ptr[ y * plane.stride + x ] = static_cast<int16_t>( n == 0 ? luma : 128 );
      }
    }
  }
}

// The film grain analysis looks at every shot start, and one access unit carries the analyses of all of a GOP's cuts:
// every parameter set must be kept until the pictures it applies to are written (EncGOP::xFilmGrainParametersAt checks).
int checkFgaSceneCuts()
{
  struct Case { int fga; int numThreads; };
  for( const Case& t : { Case{ 1, 0 }, Case{ 2, 8 } } )
  {
    vvenc_config c;
    vvenc_config_default( &c );
    fillEncoderParameters( c, false );
    c.m_GOPSize    = 32;
    c.m_fga        = t.fga;
    c.m_numThreads = t.numThreads;
    vvenc_init_config_parameter( &c );
    if( 0 != runEncoder( c, 48, false, &fillCutEvery4Frames ) )
    {
      return -1;
    }
  }
  return 0;
}

int testTimestamps()
{
  testfunc( "checkTimestampsDefault", &checkTimestampsDefault, false );
  testfunc( "checkTimestampsDefaultInvalid", &checkTimestampsInvalid, true );
  testfunc( "checkDtsDefault", &checkDtsDefault, false );
  testfunc( "checkCuTreeAccessUnits", &checkCuTreeAccessUnits, false );
  testfunc( "checkFgaSceneCuts", &checkFgaSceneCuts, false );

  return 0;
}

int inputBufTest( vvencYUVBuffer* pcYuvPicture )
{
  vvenc_config vvencParams;
  vvenc_config_default( &vvencParams );

  fillEncoderParameters( vvencParams );

  vvencEncoder *enc = vvenc_encoder_create();
  if( nullptr == enc )
  {
    return -1;
  }

  if( 0 != vvenc_encoder_open( enc, &vvencParams ) )
  {
    vvenc_encoder_close( enc );
    return -1;
  }

  vvencAccessUnit* AU = vvenc_accessUnit_alloc();
  vvenc_accessUnit_alloc_payload( AU, vvencParams.m_SourceWidth*vvencParams.m_SourceHeight );

  bool encodeDone = false;
  if( 0 != vvenc_encode( enc, pcYuvPicture, AU, &encodeDone))
  {
    vvenc_accessUnit_free( AU, true );
    vvenc_encoder_close( enc );
    return -1;
  }

  if( 0 != vvenc_encoder_close( enc ))
  {
    vvenc_accessUnit_free( AU, true );
    return -1;
  }

  vvenc_accessUnit_free( AU, true );
  return 0;
}


int invalidInputUninitialzedInputPic( )
{
  vvencYUVBuffer *pcYuvPicture = vvenc_YUVBuffer_alloc();
  if( 0 != inputBufTest( pcYuvPicture ))
  {
    vvenc_YUVBuffer_free( pcYuvPicture, true );
    return -1;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, true );

  return 0;
}

int invalidInputInvalidPicSize( )
{
  int16_t dummy = 0;

  vvencYUVBuffer *pcYuvPicture = vvenc_YUVBuffer_alloc();
  pcYuvPicture->planes[0].ptr = &dummy;
  pcYuvPicture->planes[1].ptr = &dummy;
  pcYuvPicture->planes[2].ptr = &dummy;

  if( 0 != inputBufTest( pcYuvPicture ))
  {
    vvenc_YUVBuffer_free( pcYuvPicture, false );
    return -1;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, false );

  return 0;
}

int invalidInputInvalidSampleRange( )
{
  vvenc_config vvencParams;
  vvenc_config_default( &vvencParams );
  fillEncoderParameters( vvencParams );

  vvencYUVBuffer* pcYuvPicture = vvenc_YUVBuffer_alloc();
  vvenc_YUVBuffer_alloc_buffer( pcYuvPicture, vvencParams.m_internChromaFormat, vvencParams.m_SourceWidth, vvencParams.m_SourceHeight );
  fillInputPic( pcYuvPicture, 1024 );

  if( 0 != inputBufTest( pcYuvPicture ))
  {
    vvenc_YUVBuffer_free( pcYuvPicture, true );
    return -1;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, true );

  return 0;
}

int invalidInputInvalidLumaStride( )
{
  int16_t dummy = 0;
  vvencYUVBuffer *pcYuvPicture = vvenc_YUVBuffer_alloc();

  pcYuvPicture->planes[0].ptr = &dummy;
  pcYuvPicture->planes[1].ptr = &dummy;
  pcYuvPicture->planes[2].ptr = &dummy;
  pcYuvPicture->planes[0].width  = 176;
  pcYuvPicture->planes[0].height = 144;
  pcYuvPicture->planes[0].stride = 100;

  if( 0 != inputBufTest( pcYuvPicture ))
  {
    vvenc_YUVBuffer_free( pcYuvPicture, false );
    return -1;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, false );
  return 0;
}


int invalidInputInvalidChromaStride( )
{
  int16_t dummy = 0;
  vvencYUVBuffer *pcYuvPicture = vvenc_YUVBuffer_alloc();

  pcYuvPicture->planes[0].ptr = &dummy;
  pcYuvPicture->planes[1].ptr = &dummy;
  pcYuvPicture->planes[2].ptr = &dummy;
  pcYuvPicture->planes[0].width  = 176;
  pcYuvPicture->planes[0].height = 144;
  pcYuvPicture->planes[0].stride = 100;
  pcYuvPicture->planes[1].width  = 88;
  pcYuvPicture->planes[1].height = 72;
  pcYuvPicture->planes[1].stride = 50;

  if( 0 != inputBufTest( pcYuvPicture ))
  {
    vvenc_YUVBuffer_free( pcYuvPicture, false );
    return -1;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, false );
  return 0;
}


int invalidldInputBuf( )
{
  vvenc_config vvencParams;
  vvenc_config_default( &vvencParams );

  fillEncoderParameters( vvencParams );

  vvencEncoder *enc = vvenc_encoder_create();
  if( nullptr == enc )
  {
    return -1;
  }

  if( 0 != vvenc_encoder_open( enc, &vvencParams ) )
  {
    vvenc_encoder_close( enc );
    return -1;
  }

  vvencYUVBuffer *pcYuvPicture = vvenc_YUVBuffer_alloc();
  vvenc_YUVBuffer_alloc_buffer( pcYuvPicture, vvencParams.m_internChromaFormat, vvencParams.m_SourceWidth, vvencParams.m_SourceHeight );
  fillInputPic( pcYuvPicture );

  if( 0 != inputBufTest( pcYuvPicture ))
  {
    return -1;
  }

  if( 0 != vvenc_encoder_close( enc ))
  {
    vvenc_YUVBuffer_free( pcYuvPicture, true );
    return -1;
  }

  vvenc_YUVBuffer_free( pcYuvPicture, true );

  return 0;
}


int testInvalidInputParams()
{
  testfunc( "invalidInputUninitialzedInputPic",              &invalidInputUninitialzedInputPic,         true );
  testfunc( "invalidInputInvalidSampleRange",                &invalidInputInvalidSampleRange,           true );

  testfunc( "invalidInputInvalidPicSize",                    &invalidInputInvalidPicSize,               true );
  testfunc( "invalidInputInvalidLumaStride",                 &invalidInputInvalidLumaStride,            true );
  testfunc( "invalidInputInvalidChromaStride",               &invalidInputInvalidChromaStride,          true );
 
  return 0;
}

