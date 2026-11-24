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
#include <cstddef>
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

static void initRectSliceTestConfig( vvenc_config& cfg )
{
  vvenc_config_default( &cfg );
  fillEncoderParameters( cfg, false );
  cfg.m_SourceWidth = 320;
  cfg.m_SourceHeight = 272;
  cfg.m_CTUSize = 64;
  cfg.m_level = VVENC_LEVEL4;
}

static void testRectSliceConfiguration()
{
  vvenc_config cfg;
  vvenc_config_default( &cfg );
  static_assert( sizeof( cfg.m_rectSliceTileBounds ) == 2 * VVENC_MAX_STRING_LEN,
                 "Rectangle bounds must retain the unused23 byte capacity" );
  static_assert( offsetof( vvenc_config, m_rectSliceTileBounds ) == offsetof( vvenc_config, m_cfgUnused22 ) + sizeof( bool ),
                 "Rectangle bounds must retain the unused23 position" );
  static_assert( offsetof( vvenc_config, m_listTracingChannels ) == offsetof( vvenc_config, m_rectSliceTileBounds )
                                                                 + 2 * VVENC_MAX_STRING_LEN,
                 "Rectangle bounds must not move the following configuration field" );
  TESTT( cfg.m_rectSliceTileBounds[0] != '\0', "Native rectangle bounds default must be empty" );
  vvenc_init_default( &cfg, 320, 272, 60, 0, 32, VVENC_FASTER );
  TESTT( cfg.m_rectSliceTileBounds[0] != '\0', "SDK rectangle bounds default must be empty" );

  struct RectCase
  {
    const char* name;
    std::vector<unsigned> widths, heights;
    unsigned count;
    const char* bounds;
  };
  const RectCase cases[] = {
    { "native vertical unions", { 1, 3, 1 }, { 2, 3 }, 3, "0 3 1 4 2 5" },
    { "native horizontal unions", { 1, 3, 1 }, { 1, 2, 2 }, 3, "0 2 3 5 6 8" },
    { "native two inferred vertical unions", { 1, 3, 1 }, { 2, 3 }, 2, "0 3 1 5" },
    { "native two inferred horizontal unions", { 1, 3, 1 }, { 1, 2, 2 }, 2, "0 5 6 8" },
    { "native multi-width multi-height unions", { 1, 2, 3, 1 }, { 2, 1, 3 }, 3, "0 5 2 7 8 11" },
    { "native irregular negative delta", { 1, 3, 1 }, { 1, 2, 2 }, 4, "0 0 3 6 1 2 4 8" },
    { "native whitespace-separated unions", { 1, 3, 1 }, { 2, 3 }, 3, " \t0\t3\n1 4\r\n2 5 \t" },
    { "native full rectangle", { 1, 3, 1 }, { 2, 3 }, 1, "0 5" },
    { "native one tile rectangle", { 5 }, { 5 }, 1, "0 0" },
  };
  for( const RectCase& c : cases )
  {
    initRectSliceTestConfig( cfg );
    const unsigned cols = static_cast<unsigned>( c.widths.size() );
    const unsigned rows = static_cast<unsigned>( c.heights.size() );
    unsigned width = 0, height = 0;
    for( unsigned col = 0; col < cols; ++col )
    {
      cfg.m_tileColumnWidth[col] = c.widths[col];
      width += c.widths[col];
    }
    for( unsigned row = 0; row < rows; ++row )
    {
      cfg.m_tileRowHeight[row] = c.heights[row];
      height += c.heights[row];
    }
    cfg.m_SourceWidth = width * 64;
    cfg.m_SourceHeight = height * 64 - 16;
    const std::string fullBounds = "0 " + std::to_string( cols * rows - 1 );
    for( unsigned phase = 0; phase < 6; ++phase )
    {
      const bool original = phase == 0 || phase == 1 || phase == 5;
      const bool full = phase == 3 || phase == 4;
      const char* bounds = original ? c.bounds : phase == 3 ? fullBounds.c_str() : "";
      const unsigned count = original ? c.count : full ? 1u : cols * rows;
      cfg.m_numSlicesInPic = count;
      std::memset( cfg.m_rectSliceTileBounds, 0, sizeof( cfg.m_rectSliceTileBounds ) );
      std::memcpy( cfg.m_rectSliceTileBounds, bounds, std::strlen( bounds ) );
      if( count > 1 )
      {
        cfg.m_numThreads = 8;
        cfg.m_ensureWppBitEqual = 1;
        cfg.m_useAMaxBT = 0;
        cfg.m_cabacInitPresent = 0;
        cfg.m_saoEncodingRate = 0.0;
        cfg.m_saoEncodingRateChroma = 0.0;
        cfg.m_mtProfile = 0;
        cfg.m_ifp = 0;
        cfg.m_ifpLines = 0;
        cfg.m_maxParallelFrames = 4;
        cfg.m_numParallelGOPs = 0;
      }
      try
      {
        const bool failed = vvenc_init_config_parameter( &cfg );
        TESTT( failed, c.name << " phase=" << phase );
        if( failed )
        {
          break;
        }
        TESTT( cfg.m_numSlicesInPic != count || cfg.m_numTileCols != static_cast<int>( cols )
               || cfg.m_numTileRows != static_cast<int>( rows ), c.name << " explicit counts phase=" << phase );
        TESTT( std::strcmp( cfg.m_rectSliceTileBounds, bounds ) != 0, c.name << " bounds retained phase=" << phase );
        for( unsigned col = 0; col < cols; ++col )
        {
          TESTT( cfg.m_tileColumnWidth[col] != c.widths[col], c.name << " normalized column=" << col );
        }
        for( unsigned row = 0; row < rows; ++row )
        {
          TESTT( cfg.m_tileRowHeight[row] != c.heights[row], c.name << " normalized row=" << row );
        }
        if( count > 1 )
        {
          TESTT( cfg.m_numThreads != 8 || cfg.m_maxParallelFrames != 4 || cfg.m_numParallelGOPs != 0
                 || cfg.m_ifp != 0 || cfg.m_ifpLines != 0, c.name << " workers and frame count retained, GOP/IFP disabled phase=" << phase );
        }
      }
      catch( ... )
      {
        ERROR( c.name << " configuration must not throw phase=" << phase );
        break;
      }
    }
  }

  for( int parallelFrames : { -1, 0, 1, 2, 4 } )
  {
    initRectSliceTestConfig( cfg );
    cfg.m_numSlicesInPic = 3;
    cfg.m_numThreads = 4;
    cfg.m_ensureWppBitEqual = 1;
    cfg.m_mtProfile = 0;
    cfg.m_maxParallelFrames = parallelFrames;
    cfg.m_ifp = 0;
    cfg.m_ifpLines = 0;
    cfg.m_numParallelGOPs = 0;
    const bool failed = vvenc_init_config_parameter( &cfg );
    TESTT( failed, "Multi-slice full-reference frame configuration=" << parallelFrames );
    if( failed ) continue;
    TESTT( cfg.m_maxParallelFrames != std::max( 0, parallelFrames ) || cfg.m_numThreads != 4,
           "Multi-slice frame parallelism requires an explicit frame count=" << parallelFrames );
    TESTT( cfg.m_ifp != 0 || cfg.m_ifpLines != 0 || cfg.m_numParallelGOPs != 0,
           "Multi-slice frame configuration retains GOP/IFP guard=" << parallelFrames );
    TESTT( vvenc_init_config_parameter( &cfg ) || cfg.m_maxParallelFrames != std::max( 0, parallelFrames ),
           "Multi-slice frame configuration remains stable on reinitialization=" << parallelFrames );
  }

  initRectSliceTestConfig( cfg );
  const unsigned changingWidths[] = { 3, 4, 2, 3 };
  const int changingWorkers[] = { 1, 8, 16, 8 };
  for( unsigned phase = 0; phase < 4; ++phase )
  {
    const unsigned middle = changingWidths[phase];
    cfg.m_SourceWidth = ( middle + 2 ) * 64 - 8;
    cfg.m_SourceHeight = ( middle + 2 ) * 64 - 16;
    std::memset( cfg.m_tileColumnWidth, 0, sizeof( cfg.m_tileColumnWidth ) );
    std::memset( cfg.m_tileRowHeight, 0, sizeof( cfg.m_tileRowHeight ) );
    cfg.m_tileColumnWidth[0] = 1;
    cfg.m_tileColumnWidth[1] = middle;
    cfg.m_tileColumnWidth[2] = 1;
    cfg.m_tileRowHeight[0] = 1;
    cfg.m_tileRowHeight[1] = middle + 1;
    cfg.m_numSlicesInPic = 3;
    std::memcpy( cfg.m_rectSliceTileBounds, "0 3 1 4 2 5", sizeof( "0 3 1 4 2 5" ) );
    cfg.m_numThreads = changingWorkers[phase];
    cfg.m_ensureWppBitEqual = 1;
    cfg.m_mtProfile = 0;
    cfg.m_maxParallelFrames = 4;
    cfg.m_numParallelGOPs = 0;
    cfg.m_ifp = 0;
    cfg.m_ifpLines = 0;
    const bool failed = vvenc_init_config_parameter( &cfg );
    TESTT( failed, "Revalidate changed picture and tile dimensions phase=" << phase );
    if( failed ) break;
    TESTT( cfg.m_numTileCols != 3 || cfg.m_numTileRows != 2 || cfg.m_numSlicesInPic != 3,
           "Changed geometry retains explicit tile/slice counts phase=" << phase );
    TESTT( cfg.m_tileColumnWidth[1] != middle || cfg.m_tileRowHeight[1] != middle + 1,
           "Changed geometry retains tile dimensions phase=" << phase );
    TESTT( cfg.m_numThreads != changingWorkers[phase] || cfg.m_maxParallelFrames != 4 || cfg.m_numParallelGOPs != 0
           || cfg.m_ifp != 0 || cfg.m_ifpLines != 0, "Changed geometry retains workers/frames and disables GOP/IFP phase=" << phase );
  }

  struct InvalidCase { const char* name; unsigned count; const char* bounds; };
  const InvalidCase invalidCases[] = {
    { "zero explicit count", 0, "0 3 1 4 2 5" },
    { "excess explicit count", 601, "0 3 1 4 2 5" },
    { "count not inferred from bounds", 1, "0 3 1 4 2 5" },
    { "count smaller than pairs", 2, "0 3 1 5 2 5" },
    { "count larger than pairs", 4, "0 3 1 4 2 5" },
    { "whitespace only", 3, " \t\r\n" },
    { "missing pair", 3, "0 3 1 4" },
    { "odd token count", 3, "0 3 1 4 2" },
    { "malformed token", 3, "0 3 1 x 2 5" },
    { "decimal token", 3, "0 3 1.0 4 2 5" },
    { "comma separators", 3, "0,3 1,4 2,5" },
    { "extra pair", 3, "0 3 1 4 2 5 0 0" },
    { "trailing junk", 3, "0 3 1 4 2 5x" },
    { "integer parse overflow", 3, "0 3 1 4 2 9223372036854775808" },
    { "negative tile", 3, "0 3 -1 4 2 5" },
    { "first tile out of range", 3, "0 3 6 4 2 5" },
    { "last tile out of range", 3, "0 3 1 6 2 5" },
    { "reversed columns", 3, "0 0 2 3 1 5" },
    { "reversed rows", 3, "0 0 3 1 2 5" },
    { "overlap", 3, "0 3 1 4 1 5" },
    { "gap", 3, "0 0 1 4 2 5" },
    { "first restriction with full coverage", 3, "1 4 0 3 2 5" },
    { "final restriction with full coverage", 4, "0 0 1 1 3 5 2 2" },
    { "two-slice inference", 2, "0 0 2 5" },
    { "one partial rectangle", 1, "0 3" },
  };
  for( const InvalidCase& c : invalidCases )
  {
    initRectSliceTestConfig( cfg );
    cfg.m_tileColumnWidth[0] = 1;
    cfg.m_tileColumnWidth[1] = 3;
    cfg.m_tileColumnWidth[2] = 1;
    cfg.m_tileRowHeight[0] = 2;
    cfg.m_tileRowHeight[1] = 3;
    cfg.m_numSlicesInPic = c.count;
    std::strcpy( cfg.m_rectSliceTileBounds, c.bounds );
    try
    {
      TESTT( !vvenc_init_config_parameter( &cfg ), "Native rectangle must reject " << c.name );
    }
    catch( ... )
    {
      ERROR( "Native rectangle rejection must not throw: " << c.name );
    }
  }

  for( const auto& c : { std::make_pair( "0 0", true ), std::make_pair( "garbage", false ),
                         std::make_pair( "0 1", false ), std::make_pair( "0 0 0 0", false ) } )
  {
    initRectSliceTestConfig( cfg );
    std::strcpy( cfg.m_rectSliceTileBounds, c.first );
    TESTT( vvenc_init_config_parameter( &cfg ) == c.second, "One-slice bounds without explicit tiles: " << c.first );
  }

  initRectSliceTestConfig( cfg );
  cfg.m_SourceWidth = 416;
  cfg.m_SourceHeight = 240;
  cfg.m_numThreads = 1;
  TESTT( vvenc_set_param( &cfg, VVENC_OPT_TILES, "2x2" ), "Inferred tile signaling setup" );
  for( unsigned phase = 0; phase < 6; phase++ )
  {
    TESTT( vvenc_init_config_parameter( &cfg ), "Inferred tile signaling initialization=" << phase );
    TESTT( cfg.m_numExpTileCols != 1 || cfg.m_numExpTileRows != 1,
           "Repeated initialization must preserve inferred tile signaling phase=" << phase );
  }

  // A raw SDK field need not originate from the string parser: bound every read before parsing it.
  initRectSliceTestConfig( cfg );
  cfg.m_numSlicesInPic = 3;
  std::memset( cfg.m_rectSliceTileBounds, '1', sizeof( cfg.m_rectSliceTileBounds ) );
  vvencEncoder* enc = nullptr;
  try
  {
    TESTT( !vvenc_init_config_parameter( &cfg ), "Unterminated raw rectangle field must be rejected" );
    enc = vvenc_encoder_create();
    TESTT( enc == nullptr, "Create encoder for raw rectangle validation" );
    if( enc )
    {
      TESTT( vvenc_check_config( enc, &cfg ) == 0, "Native check_config must reject unterminated rectangle field" );
    }
  }
  catch( ... )
  {
    ERROR( "Unterminated raw rectangle field rejection must not throw" );
  }
  if( enc )
  {
    vvenc_encoder_close( enc );
  }
}

static void testRectSliceStringApi()
{
  vvenc_config cfg;
  initRectSliceTestConfig( cfg );
  TESTT( cfg.m_rectSliceTileBounds[0] != '\0', "String API rectangle bounds default must be empty" );
  struct RectCase
  {
    const char* name;
    const char* tiles;
    const char* columnWidths;
    const char* rowHeights;
    unsigned count;
    const char* bounds;
  };
  const RectCase cases[] = {
    { "vertical unions", "3x2", nullptr, nullptr, 3, "0 3 1 4 2 5" },
    { "horizontal unions", "3x3", nullptr, nullptr, 3, "0 2 3 5 6 8" },
    { "two inferred vertical unions", "3x2", nullptr, nullptr, 2, "0 3 1 5" },
    { "two inferred horizontal unions", "3x3", nullptr, nullptr, 2, "0 5 6 8" },
    { "nonuniform multi-width multi-height unions", nullptr, "1 2 3 1", "2 1 3", 3, "0 5 2 7 8 11" },
    { "irregular negative delta", nullptr, "1 3", "1 2", 4, "0 0 3 6 1 2 4 8" },
    { "tabs and leading/trailing whitespace", "3x2", nullptr, nullptr, 3, " \t0\t3 1 4 2 5 \t" },
    { "multiline whitespace", "3x2", nullptr, nullptr, 3, "0 3\n1 4\n2 5" },
    { "full rectangle", "3x2", nullptr, nullptr, 1, "0 5" },
    { "one tile rectangle", "1x1", nullptr, nullptr, 1, "0 0" },
  };
  for( const RectCase& c : cases )
  {
    for( const char* option : { "RectSliceTileBounds", VVENC_OPT_RECTSLICEBOUNDS } )
    {
      initRectSliceTestConfig( cfg );
      if( c.columnWidths && std::strcmp( c.columnWidths, "1 2 3 1" ) == 0 )
      {
        cfg.m_SourceWidth = 448;
        cfg.m_SourceHeight = 368;
      }
      if( c.tiles )
      {
        TESTT( vvenc_set_param( &cfg, VVENC_OPT_TILES, c.tiles ), c.name << " Tiles API" );
      }
      if( c.columnWidths )
      {
        TESTT( vvenc_set_param( &cfg, "TileColumnWidthArray", c.columnWidths ), c.name << " column array API" );
        TESTT( vvenc_set_param( &cfg, "TileRowHeightArray", c.rowHeights ), c.name << " row array API" );
      }
      const std::string count = std::to_string( c.count );
      TESTT( vvenc_set_param( &cfg, "Slices", count.c_str() ), c.name << " explicit slice count API" );
      TESTT( vvenc_set_param( &cfg, option, c.bounds ), c.name << " " << option );
      TESTT( std::strcmp( cfg.m_rectSliceTileBounds, c.bounds ) != 0, c.name << " parser must preserve all pairs" );
      TESTT( cfg.m_numSlicesInPic != c.count, c.name << " parser must not infer slice count" );
      try
      {
        TESTT( vvenc_init_config_parameter( &cfg ), c.name << " string API configuration" );
        TESTT( cfg.m_numSlicesInPic != c.count, c.name << " normalization must preserve explicit count" );
      }
      catch( ... )
      {
        ERROR( c.name << " string API configuration must not throw" );
      }
    }
  }

  struct InvalidCase { const char* name; unsigned count; const char* bounds; };
  const InvalidCase invalidCases[] = {
    { "required count left at default", 1, "0 3 1 4 2 5" },
    { "zero count", 0, "0 3 1 4 2 5" },
    { "excess count", 601, "0 3 1 4 2 5" },
    { "count mismatch", 4, "0 3 1 4 2 5" },
    { "odd tokens", 3, "0 3 1 4 2" },
    { "malformed token", 3, "0 3 1 x 2 5" },
    { "extra pair", 3, "0 3 1 4 2 5 0 0" },
    { "out of range", 3, "0 3 1 4 2 6" },
    { "negative index", 3, "0 3 -1 4 2 5" },
    { "reversed corners", 3, "0 0 2 3 1 5" },
    { "overlap", 3, "0 3 1 4 1 5" },
    { "gap", 3, "0 0 1 4 2 5" },
    { "first restriction", 3, "1 4 0 3 2 5" },
    { "final restriction", 4, "0 0 1 1 3 5 2 2" },
    { "two-slice inference", 2, "0 0 2 5" },
  };
  for( const InvalidCase& c : invalidCases )
  {
    initRectSliceTestConfig( cfg );
    cfg.m_numSlicesInPic = c.count;
    TESTT( vvenc_set_param( &cfg, VVENC_OPT_TILES, "3x2" ), c.name << " invalid layout tile setup" );
    // This option stores text; semantic rejection belongs to config initialization, not truncation.
    TESTT( vvenc_set_param( &cfg, VVENC_OPT_RECTSLICEBOUNDS, c.bounds ), c.name << " text storage API" );
    TESTT( cfg.m_numSlicesInPic != c.count, c.name << " must retain explicit count even for invalid bounds" );
    try
    {
      TESTT( !vvenc_init_config_parameter( &cfg ), "String API rectangle must reject " << c.name );
    }
    catch( ... )
    {
      ERROR( c.name << " string API rectangle rejection must not throw" );
    }
  }

  for( const char* option : { "RectSliceTileBounds", VVENC_OPT_RECTSLICEBOUNDS } )
  {
    initRectSliceTestConfig( cfg );
    const size_t capacity = sizeof( cfg.m_rectSliceTileBounds );
    const std::string validBounds = "0 3 1 4 2 5";
    const std::string largest = validBounds + std::string( capacity - 1 - validBounds.size(), ' ' );
    cfg.m_numSlicesInPic = 3;
    TESTT( vvenc_set_param( &cfg, VVENC_OPT_TILES, "3x2" ), "Maximum-length rectangle tile setup" );
    TESTT( vvenc_set_param( &cfg, option, largest.c_str() ), "Capacity minus one rectangle text must fit" );
    TESTT( cfg.m_rectSliceTileBounds[capacity - 1] != '\0' || std::strcmp( cfg.m_rectSliceTileBounds, largest.c_str() ) != 0,
           "Maximum-length rectangle text must remain terminated and untruncated" );
    TESTT( vvenc_init_config_parameter( &cfg ), "Maximum-length valid rectangle text must initialize" );
    for( const size_t length : { capacity, capacity + 1, capacity * 2 } )
    {
      initRectSliceTestConfig( cfg );
      cfg.m_cfgUnused22 = true;
      cfg.m_listTracingChannels = true;
      std::strcpy( cfg.m_traceRule, "rectangle-overflow-sentinel" );
      const std::string oversized = validBounds + std::string( length - validBounds.size(), ' ' );
      TESTT( vvenc_set_param( &cfg, option, oversized.c_str() ) != VVENC_PARAM_BAD_VALUE,
             "Rectangle string overflow must reject length=" << length );
      TESTT( std::memchr( cfg.m_rectSliceTileBounds, '\0', capacity ) == nullptr,
             "Rejected rectangle string must still be safely terminated" );
      TESTT( !cfg.m_cfgUnused22 || !cfg.m_listTracingChannels
             || std::strcmp( cfg.m_traceRule, "rectangle-overflow-sentinel" ) != 0,
             "Rectangle string overflow must not overwrite adjacent fields" );
      TESTT( vvenc_set_param( &cfg, option, validBounds.c_str() ), "Rectangle parser recovery after overflow" );
      TESTT( std::strcmp( cfg.m_rectSliceTileBounds, validBounds.c_str() ) != 0, "Recovery must replace rejected text" );
    }
    for( const char* empty : { "", "[]", "empty" } )
    {
      TESTT( vvenc_set_param( &cfg, option, validBounds.c_str() ), "Set rectangle bounds before clearing" );
      TESTT( vvenc_set_param( &cfg, option, empty ), "Clear rectangle bounds to automatic layout" );
      TESTT( cfg.m_rectSliceTileBounds[0] != '\0', "Clearing rectangle bounds must restore empty default" );
    }
  }

  // Revalidation must not skip the new rectangle field after tile arrays have been normalized.
  initRectSliceTestConfig( cfg );
  cfg.m_numSlicesInPic = 3;
  TESTT( vvenc_set_param( &cfg, VVENC_OPT_TILES, "3x2" ), "Repeated rectangle tile setup" );
  TESTT( vvenc_set_param( &cfg, VVENC_OPT_RECTSLICEBOUNDS, "0 3 1 4 2 5" ), "Repeated valid rectangle setup" );
  TESTT( vvenc_init_config_parameter( &cfg ), "Initialize rectangle before invalid replacement" );
  TESTT( vvenc_set_param( &cfg, VVENC_OPT_RECTSLICEBOUNDS, "0 3 1 4 1 5" ), "Replace normalized rectangle with overlap" );
  TESTT( !vvenc_init_config_parameter( &cfg ), "Repeated initialization must reject overlapping replacement rectangles" );
}

static void testIfpTileRowConfiguration()
{
  for( int ifp : { 0, 1 } )
  {
    for( bool stringApi : { false, true } )
    {
      for( int variant = 0; variant < 3; ++variant )
      {
        vvenc_config cfg;
        initRectSliceTestConfig( cfg );
        cfg.m_numThreads = 4;
        cfg.m_mtProfile = 0;
        cfg.m_ifp = ifp;
        cfg.m_ifpLines = ifp;
        cfg.m_maxParallelFrames = 2;
        cfg.m_numParallelGOPs = 0;
        cfg.m_alfTempPred = 0;
        const char* heights = variant == 0 ? "5" : variant == 1 ? "2" : "2 2 1";
        if( stringApi )
        {
          TESTT( vvenc_set_param( &cfg, "TileRowHeightArray", heights ), "Implicit IFP tile-row setup" );
        }
        else
        {
          cfg.m_tileRowHeight[0] = variant == 0 ? 5 : 2;
          if( variant == 2 )
          {
            cfg.m_tileRowHeight[1] = 2;
            cfg.m_tileRowHeight[2] = 1;
          }
        }
        const bool expectedError = ifp && variant != 0;
        for( int phase = 0; phase < 2; ++phase )
        {
          TESTT( vvenc_init_config_parameter( &cfg ) != expectedError,
                 "Implicit IFP tile-row guard ifp=" << ifp << " stringApi=" << stringApi << " heights=" << heights << " phase=" << phase );
          TEST( cfg.m_numTileRows != (variant == 0 ? 1 : 3) || cfg.m_ifp != ifp );
        }
      }
    }
  }
}

static void testMultiSliceConfiguration()
{
  for( unsigned count : { 0u, 1u, 2u, 3u, 4u, 601u } )
  {
    vvenc_config cfg;
    vvenc_config_default( &cfg );
    fillEncoderParameters( cfg, false );
    cfg.m_numSlicesInPic = count;
    cfg.m_numThreads = 8;
    cfg.m_mtProfile = 0;
    cfg.m_ifp = 1;
    cfg.m_ifpLines = 2;
    cfg.m_maxParallelFrames = 4;
    cfg.m_numParallelGOPs = 0;
    const bool valid = count >= 1 && count <= 3;
    TESTT( vvenc_init_config_parameter( &cfg ) == valid, "Multi-slice count validation" );
    if( valid && count > 1 )
    {
      TEST( cfg.m_numThreads != 8 || cfg.m_maxParallelFrames != 4 || cfg.m_numParallelGOPs != 0 || cfg.m_ifp != 1 || cfg.m_ifpLines != 2 );
      TEST( cfg.m_numTileCols != 1 || cfg.m_numTileRows != 1 );
      TESTT( vvenc_init_config_parameter( &cfg ), "Multi-slice repeated initialization" );
      TEST( cfg.m_numSlicesInPic != count );
    }
  }

  for( int variant = 0; variant < 5; ++variant )
  {
    vvenc_config cfg;
    vvenc_config_default( &cfg );
    fillEncoderParameters( cfg, false );
    cfg.m_numSlicesInPic = 3;
    cfg.m_numThreads = 4;
    cfg.m_mtProfile = 0;
    cfg.m_ifp = 0;
    cfg.m_ifpLines = 0;
    cfg.m_maxParallelFrames = variant == 2 ? 0 : 2;
    cfg.m_numParallelGOPs = variant == 0 ? -1 : 2;
    cfg.m_RCTargetBitrate = variant == 3 ? 200000 : 0;
    cfg.m_RCMaxBitrate = variant == 4 ? 300000 : 0;
    const bool expectedError = variant >= 2;
    TESTT( vvenc_init_config_parameter( &cfg ) != expectedError, "Multi-slice GOP read-ahead guards" );
    if( !expectedError )
    {
      TEST( cfg.m_numParallelGOPs != (variant == 0 ? 0 : 2) || cfg.m_ifp != 0 || cfg.m_ifpLines != 0 );
      TESTT( vvenc_init_config_parameter( &cfg ), "Repeated GOP read-ahead initialization" );
    }
  }

  for( int variant = 0; variant < 16; ++variant )
  {
    vvenc_config cfg;
    initRectSliceTestConfig( cfg );
    cfg.m_numSlicesInPic = 3;
    cfg.m_numThreads = 4;
    cfg.m_mtProfile = variant == 2 ? 3 : 0;
    cfg.m_ifp = variant == 2 ? -1 : 1;
    cfg.m_ifpLines = variant == 0 ? 1 : (variant == 12 ? 0 : 2);
    cfg.m_maxParallelFrames = variant == 3 ? 0 : (variant == 4 ? 1 : 4);
    cfg.m_numParallelGOPs = variant == 5 ? 2 : 0;
    cfg.m_RCTargetBitrate = variant == 7 ? 200000 : 0;
    cfg.m_RCMaxBitrate = variant == 8 ? 300000 : 0;
    cfg.m_RCNumPasses = variant == 9 ? 2 : 1;
    cfg.m_RCPass = variant == 13 ? 1 : -1;
    cfg.m_LookAhead = variant == 10 ? 1 : 0;
    cfg.m_alfTempPred = variant == 11 ? 1 : 0;
    if( variant == 1 )
      TESTT( vvenc_set_param( &cfg, "TileColumnWidthArray", "1 3 1" ), "IFP asymmetric columns" );
    if( variant == 6 )
    {
      cfg.m_numSlicesInPic = 6;
      TESTT( vvenc_set_param( &cfg, "Tiles", "3x2" ), "IFP multiple tile-row rejection setup" );
    }
    if( variant >= 14 )
      TESTT( vvenc_set_param( &cfg, "TileRowHeightArray", variant == 14 ? "2" : "2 2 1" ), "Multi-slice implicit IFP tile-row setup" );
    const bool expectedError = variant >= 3;
    TESTT( vvenc_init_config_parameter( &cfg ) != expectedError, "Multi-slice IFP guards variant=" << variant );
    if( !expectedError )
    {
      TEST( cfg.m_ifp != (variant == 2 ? 0 : 1) || cfg.m_ifpLines != (variant == 2 ? 0 : variant == 0 ? 1 : 2) );
      TEST( cfg.m_numTileRows != 1 || cfg.m_numParallelGOPs != 0 );
      TESTT( vvenc_init_config_parameter( &cfg ), "Repeated multi-slice IFP initialization" );
    }
  }

  struct TileCase
  {
    const char* name;
    const char* tiles;
    const char* columnWidths;
    const char* rowHeights;
    std::vector<unsigned> widths, heights;
  };
  const TileCase tileCases[] = {
    { "explicit vertical tiles", "2x1", nullptr, nullptr, { 3, 2 }, { 5 } },
    { "explicit horizontal tiles", "1x2", nullptr, nullptr, { 5 }, { 3, 2 } },
    { "explicit grid", "2x2", nullptr, nullptr, { 3, 2 }, { 3, 2 } },
    { "explicit tile count exceeds CTU rows", "3x2", nullptr, nullptr, { 2, 2, 1 }, { 3, 2 } },
    { "implicit columns", nullptr, "2", nullptr, { 2, 2, 1 }, { 5 } },
    { "implicit rows", nullptr, nullptr, "2", { 5 }, { 2, 2, 1 } },
    { "implicit grid", nullptr, "2", "2", { 2, 2, 1 }, { 2, 2, 1 } },
    { "implicit unequal grid", nullptr, "1 3", "1 2", { 1, 3, 1 }, { 1, 2, 2 } },
  };
  for( const TileCase& c : tileCases )
  {
    const unsigned cols = static_cast<unsigned>( c.widths.size() );
    const unsigned rows = static_cast<unsigned>( c.heights.size() );
    const unsigned numTiles = cols * rows;
    for( const unsigned count : { numTiles, numTiles + 1, numTiles > 2 ? numTiles - 1 : numTiles + 2 } )
    {
      vvenc_config tiledCfg;
      vvenc_config_default( &tiledCfg );
      fillEncoderParameters( tiledCfg, false );
      tiledCfg.m_SourceWidth = 320;
      tiledCfg.m_SourceHeight = 272;
      tiledCfg.m_CTUSize = 64;
      tiledCfg.m_level = VVENC_LEVEL4;
      tiledCfg.m_numSlicesInPic = count;
      if( c.tiles )
      {
        TESTT( vvenc_set_param( &tiledCfg, "Tiles", c.tiles ), c.name << " Tiles API" );
      }
      if( c.columnWidths )
      {
        TESTT( vvenc_set_param( &tiledCfg, "TileColumnWidthArray", c.columnWidths ), c.name << " column array API" );
      }
      if( c.rowHeights )
      {
        TESTT( vvenc_set_param( &tiledCfg, "TileRowHeightArray", c.rowHeights ), c.name << " row array API" );
      }
      for( unsigned init = 0; init < 3; ++init )
      {
        tiledCfg.m_numThreads = 8;
        tiledCfg.m_mtProfile = 0;
        tiledCfg.m_ifp = 0;
        tiledCfg.m_ifpLines = 0;
        tiledCfg.m_maxParallelFrames = 4;
        tiledCfg.m_numParallelGOPs = 0;
        const bool valid = count == numTiles;
        const bool failed = vvenc_init_config_parameter( &tiledCfg );
        TESTT( failed == valid, c.name << " slices=" << count << " actual tiles=" << numTiles << " init=" << init );
        if( failed || !valid )
        {
          break;
        }
        TESTT( tiledCfg.m_numSlicesInPic != count || tiledCfg.m_numTileCols != static_cast<int>( cols )
               || tiledCfg.m_numTileRows != static_cast<int>( rows ), c.name << " normalized tile/slice counts" );
        TESTT( tiledCfg.m_numThreads != 8 || tiledCfg.m_maxParallelFrames != 4 || tiledCfg.m_numParallelGOPs != 0
               || tiledCfg.m_ifp != 0 || tiledCfg.m_ifpLines != 0, c.name << " workers and frame count retained, GOP/IFP disabled init=" << init );
        for( unsigned col = 0; col < cols; ++col )
        {
          TESTT( tiledCfg.m_tileColumnWidth[col] != c.widths[col], c.name << " normalized column=" << col << " init=" << init );
        }
        for( unsigned row = 0; row < rows; ++row )
        {
          TESTT( tiledCfg.m_tileRowHeight[row] != c.heights[row], c.name << " normalized row=" << row << " init=" << init );
        }
      }
    }
  }

  vvenc_config cfg;
  vvenc_config_default( &cfg );
  fillEncoderParameters( cfg, false );
  cfg.m_numSlicesInPic = 2;
  cfg.m_tileColumnWidth[0] = 1;
  TESTT( !vvenc_init_config_parameter( &cfg ), "Multi-slice implicit tile count mismatch must be rejected" );

  vvenc_config_default( &cfg );
  fillEncoderParameters( cfg, false );
  cfg.m_numSlicesInPic = 2;
  cfg.m_CTUSize = 0;
  TESTT( !vvenc_init_config_parameter( &cfg ), "Invalid CTU size must not reach slice-map division" );

  vvenc_config_default( &cfg );
  fillEncoderParameters( cfg, false );
  cfg.m_SourceHeight = 128;
  cfg.m_conformanceWindowMode = 2;
  cfg.m_aiPad[1] = 16;
  cfg.m_numSlicesInPic = 3;
  TESTT( vvenc_init_config_parameter( &cfg ), "Slice count must use padded CTU rows" );
  TEST( vvenc_init_config_parameter( &cfg ) );

  vvenc_config_default( &cfg );
  fillEncoderParameters( cfg, false );
  cfg.m_SourceWidth = 32;
  cfg.m_SourceHeight = 1088;
  cfg.m_FrameRate = 1;
  cfg.m_CTUSize = 32;
  cfg.m_level = VVENC_LEVEL2;
  cfg.m_numSlicesInPic = 18;
  TESTT( !vvenc_init_config_parameter( &cfg ), "Multi-slice level limit must be enforced" );

  testRectSliceConfiguration();
}

int testLibParameterRanges()
{
  testIfpTileRowConfiguration();
  testMultiSliceConfiguration();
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

  // block importance mapping: 0 (off), 1 (CU-tree) or 2 (from MCTF)
  testParamList( "BIM",                                    vvencParams.m_blockImportanceMapping,     vvencParams, { 0,1,2 } );
  testParamList( "BIM",                                    vvencParams.m_blockImportanceMapping,     vvencParams, { -1,3 }, true );
  testParamList( "CuTreeBlockSize",                        vvencParams.m_cuTreeBlockSize,            vvencParams, { -1,16,32 } );
  testParamList( "CuTreeBlockSize",                        vvencParams.m_cuTreeBlockSize,            vvencParams, { 0,8,64 }, true );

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

int checkSDKOnePassRCEof()
{
  for( int frames : { 17, 33, 129 } )
  {
    for( unsigned slices : { 1u, 3u } )
    {
      for( int threads : { 1, 4 } )
      {
        vvenc_config cfg;
        vvenc_init_default( &cfg, 176, 144, 60, 500000, VVENC_AUTO_QP, VVENC_FASTER );
        cfg.m_CTUSize = 64;
        cfg.m_GOPSize = 16;
        cfg.m_IntraPeriod = 128;
        cfg.m_poc0idr = 1;
        cfg.m_RCNumPasses = 1;
        cfg.m_LookAhead = 1;
        cfg.m_numSlicesInPic = slices;
        cfg.m_numThreads = threads;
        cfg.m_mtProfile = 0;
        cfg.m_maxParallelFrames = 2;
        cfg.m_numParallelGOPs = 0;
        cfg.m_ifp = 0;
        cfg.m_ifpLines = 0;
        vvencEncoder* enc = vvenc_encoder_create();
        if( !enc ) return -1;
        if( vvenc_encoder_open( enc, &cfg ) )
        {
          vvenc_encoder_close( enc );
          return -1;
        }
        vvenc_get_config( enc, &cfg );
        bool failed = cfg.m_numSlicesInPic != slices || cfg.m_numThreads != threads
                      || cfg.m_maxParallelFrames != 2 || cfg.m_LookAhead != 1;
        vvencAccessUnit* au = vvenc_accessUnit_alloc();
        vvenc_accessUnit_alloc_payload( au, cfg.m_SourceWidth * cfg.m_SourceHeight );
        vvencYUVBuffer* input = vvenc_YUVBuffer_alloc();
        vvenc_YUVBuffer_alloc_buffer( input, cfg.m_internChromaFormat, cfg.m_SourceWidth, cfg.m_SourceHeight );
        fillInputPic( input );
        bool done = false;
        int count = 0;
        for( int call = 0; !failed && call < 2 * frames + 2 && !done; ++call )
        {
          failed = vvenc_encode( enc, call < frames ? input : nullptr, au, &done ) != 0;
          count += au->payloadUsedSize > 0;
          failed |= done && call < frames - 1;
        }
        failed |= !done || count != frames;
        vvenc_YUVBuffer_free( input, true );
        vvenc_accessUnit_free( au, true );
        failed |= vvenc_encoder_close( enc ) != 0;
        if( failed ) return -1;
      }
    }
  }
  return 0;
}

int checkSDKMultiSliceIFPEof()
{
  for( int frames : { 1, 2, 3, 17 } )
  {
    for( int tileColumns : { 1, 3 } )
    {
      for( int lines : { 1, 2 } )
      {
        for( int threads : { 1, 4 } )
        {
          vvenc_config cfg;
          vvenc_init_default( &cfg, 320, 272, 60, 0, 42, VVENC_FASTER );
          cfg.m_level = VVENC_LEVEL4;
          cfg.m_CTUSize = 64;
          cfg.m_GOPSize = 16;
          cfg.m_IntraPeriod = 32;
          cfg.m_poc0idr = 1;
          cfg.m_RCNumPasses = 1;
          cfg.m_LookAhead = 0;
          cfg.m_numSlicesInPic = 3;
          cfg.m_numThreads = threads;
          cfg.m_mtProfile = 0;
          cfg.m_maxParallelFrames = 4;
          cfg.m_numParallelGOPs = 0;
          cfg.m_ifp = 1;
          cfg.m_ifpLines = lines;
          cfg.m_alfTempPred = 0;
          cfg.m_usePerceptQPA = false;
          cfg.m_vvencMCTF.MCTF = 0;
          cfg.m_blockImportanceMapping = false;
          cfg.m_numTileCols = tileColumns;
          cfg.m_numTileRows = 1;
          if( tileColumns == 3 )
          {
            cfg.m_tileColumnWidth[0] = 1;
            cfg.m_tileColumnWidth[1] = 3;
            cfg.m_tileColumnWidth[2] = 1;
          }
          vvencEncoder* enc = vvenc_encoder_create();
          if( !enc ) return -1;
          if( vvenc_encoder_open( enc, &cfg ) )
          {
            std::cerr << "IFP EOF open failed frames=" << frames << " tiles=" << tileColumns << " lines=" << lines
                      << " threads=" << threads << ": " << vvenc_get_last_error( enc ) << std::endl;
            vvenc_encoder_close( enc );
            return -1;
          }
          vvenc_get_config( enc, &cfg );
          bool failed = cfg.m_numSlicesInPic != 3 || cfg.m_numThreads != threads || cfg.m_maxParallelFrames != 4
                        || cfg.m_ifp != 1 || cfg.m_ifpLines != lines || cfg.m_numTileCols != tileColumns || cfg.m_numTileRows != 1;
          vvencAccessUnit* au = vvenc_accessUnit_alloc();
          vvenc_accessUnit_alloc_payload( au, cfg.m_SourceWidth * cfg.m_SourceHeight );
          vvencYUVBuffer* input = vvenc_YUVBuffer_alloc();
          vvenc_YUVBuffer_alloc_buffer( input, cfg.m_internChromaFormat, cfg.m_SourceWidth, cfg.m_SourceHeight );
          fillInputPic( input );
          bool done = false;
          int count = 0;
          for( int call = 0; !failed && call < 2 * frames + 2 && !done; ++call )
          {
            failed = vvenc_encode( enc, call < frames ? input : nullptr, au, &done ) != 0;
            count += au->payloadUsedSize > 0;
            failed |= done && call < frames - 1;
          }
          failed |= !done || count != frames;
          if( failed )
            std::cerr << "IFP EOF encode failed frames=" << frames << " tiles=" << tileColumns << " lines=" << lines
                      << " threads=" << threads << " done=" << done << " output=" << count
                      << " normalized=" << cfg.m_numSlicesInPic << ',' << cfg.m_numThreads << ',' << cfg.m_maxParallelFrames
                      << ',' << cfg.m_ifp << ',' << (int)cfg.m_ifpLines << ',' << cfg.m_numTileCols << ',' << cfg.m_numTileRows
                      << ": " << vvenc_get_last_error( enc ) << std::endl;
          vvenc_YUVBuffer_free( input, true );
          vvenc_accessUnit_free( au, true );
          const int closeError = vvenc_encoder_close( enc );
          if( closeError )
            std::cerr << "IFP EOF close failed frames=" << frames << " tiles=" << tileColumns << " lines=" << lines
                      << " threads=" << threads << " error=" << closeError << std::endl;
          failed |= closeError != 0;
          if( failed ) return -1;
        }
      }
    }
  }
  return 0;
}

int checkSDKMultiSliceQpaHistoryEof()
{
  for( int frames : { 1, 3, 17 } )
  {
    for( bool allIntra : { true, false } )
    {
      for( int tileColumns : { 1, 3 } )
      {
        for( int threads : { 1, 4 } )
        {
          const int gopSize = allIntra ? 1 : 16;
          const int intraPeriod = allIntra ? 1 : 32;
          // Mode 2 is deliberately normalized to 1 for GOPSize <= 8. Hierarchical cases must retain pumping history.
          const int temporalFilterMode = allIntra ? 1 : 2;
          vvenc_config cfg;
          vvenc_init_default( &cfg, 320, 272, 60, 0, 42, VVENC_FASTER );
          cfg.m_level = VVENC_LEVEL4;
          cfg.m_CTUSize = 64;
          cfg.m_GOPSize = gopSize;
          cfg.m_IntraPeriod = intraPeriod;
          cfg.m_DecodingRefreshType = allIntra ? VVENC_DRT_NONE : VVENC_DRT_CRA;
          cfg.m_picReordering = !allIntra;
          cfg.m_sliceTypeAdapt = 0;
          cfg.m_poc0idr = 1;
          cfg.m_RCMaxBitrate = 0;
          cfg.m_RCNumPasses = 1;
          cfg.m_RCPass = -1;
          cfg.m_LookAhead = 0;
          cfg.m_numSlicesInPic = 3;
          cfg.m_numThreads = threads;
          cfg.m_mtProfile = 0;
          cfg.m_maxParallelFrames = 2;
          cfg.m_numParallelGOPs = 0;
          cfg.m_ifp = 1;
          cfg.m_ifpLines = 1;
          cfg.m_alfTempPred = 0;
          cfg.m_usePerceptQPA = true;
          cfg.m_usePerceptQPATempFiltISlice = 2;
          cfg.m_vvencMCTF.MCTF = 1;
          cfg.m_blockImportanceMapping = false;
          cfg.m_numTileCols = tileColumns;
          cfg.m_numTileRows = 1;
          if( tileColumns == 3 )
          {
            cfg.m_tileColumnWidth[0] = 1;
            cfg.m_tileColumnWidth[1] = 3;
            cfg.m_tileColumnWidth[2] = 1;
          }
          vvencEncoder* enc = vvenc_encoder_create();
          if( !enc )
          {
            std::cerr << "QPA history EOF create failed frames=" << frames << " GOP=" << gopSize << " intra=" << intraPeriod
                      << " tiles=" << tileColumns << " threads=" << threads << std::endl;
            return -1;
          }
          if( vvenc_encoder_open( enc, &cfg ) )
          {
            std::cerr << "QPA history EOF open failed frames=" << frames << " GOP=" << gopSize << " intra=" << intraPeriod
                      << " tiles=" << tileColumns << " threads=" << threads << ": " << vvenc_get_last_error( enc ) << std::endl;
            vvenc_encoder_close( enc );
            return -1;
          }
          bool failed = vvenc_get_config( enc, &cfg ) != 0;
          failed |= cfg.m_numSlicesInPic != 3 || cfg.m_numThreads != threads || cfg.m_maxParallelFrames != 2
                    || cfg.m_ifp != 1 || cfg.m_ifpLines != 1 || cfg.m_numParallelGOPs != 0
                    || cfg.m_numTileCols != tileColumns || cfg.m_numTileRows != 1
                    || cfg.m_GOPSize != gopSize || cfg.m_IntraPeriod != intraPeriod || cfg.m_picReordering != !allIntra
                    || cfg.m_DecodingRefreshType != ( allIntra ? VVENC_DRT_NONE : VVENC_DRT_CRA )
                    || cfg.m_sliceTypeAdapt != 0 || cfg.m_poc0idr != 1 || cfg.m_CTUSize != 64
                    || !cfg.m_usePerceptQPA || cfg.m_usePerceptQPATempFiltISlice != temporalFilterMode
                    || cfg.m_vvencMCTF.MCTF != 1 || cfg.m_cuQpDeltaSubdiv != 2 || cfg.m_maxDeltaQP <= 0
                    || cfg.m_blockImportanceMapping != 0 || cfg.m_alfTempPred != 0
                    || cfg.m_QP != 42 || cfg.m_RCTargetBitrate != 0 || cfg.m_RCMaxBitrate != INT32_MAX
                    || cfg.m_RCNumPasses != 1 || cfg.m_RCPass != -1 || cfg.m_LookAhead != 0;
          vvencAccessUnit* au = nullptr;
          vvencYUVBuffer* input = nullptr;
          if( !failed )
          {
            au = vvenc_accessUnit_alloc();
            input = vvenc_YUVBuffer_alloc();
            failed = !au || !input;
            if( !failed )
            {
              vvenc_accessUnit_alloc_payload( au, cfg.m_SourceWidth * cfg.m_SourceHeight );
              vvenc_YUVBuffer_alloc_buffer( input, cfg.m_internChromaFormat, cfg.m_SourceWidth, cfg.m_SourceHeight );
              failed = !au->payload;
              for( int comp = 0; comp < VVENC_MAX_NUM_COMP; ++comp )
                failed |= input->planes[comp].width > 0 && !input->planes[comp].ptr;
              if( !failed ) fillInputPic( input );
            }
          }
          bool done = false;
          int count = 0;
          int submitted = 0;
          int calls = 0;
          for( ; !failed && calls < 2 * frames + 2 && !done; ++calls )
          {
            failed = vvenc_encode( enc, calls < frames ? input : nullptr, au, &done ) != 0;
            if( !failed )
            {
              submitted += calls < frames;
              count += au->payloadUsedSize > 0;
            }
            failed |= done && submitted < frames;
          }
          failed |= !done || submitted != frames || count != frames;
          if( failed )
            std::cerr << "QPA history EOF failed frames=" << frames << " GOP=" << gopSize << " intra=" << intraPeriod
                      << " tiles=" << tileColumns << " threads=" << threads << " calls=" << calls
                      << " submitted=" << submitted << " done=" << done << " output=" << count
                      << " normalized slices/threads/cap/IFP/lines/tiles=" << cfg.m_numSlicesInPic << ',' << cfg.m_numThreads
                      << ',' << cfg.m_maxParallelFrames << ',' << cfg.m_ifp << ',' << (int)cfg.m_ifpLines
                      << ',' << cfg.m_numTileCols << ',' << cfg.m_numTileRows
                      << " QPA/tempfilt/MCTF/DQP=" << cfg.m_usePerceptQPA << ',' << cfg.m_usePerceptQPATempFiltISlice
                      << ',' << cfg.m_vvencMCTF.MCTF << ',' << cfg.m_cuQpDeltaSubdiv << ',' << cfg.m_maxDeltaQP
                      << " GOP/intra=" << cfg.m_GOPSize << ',' << cfg.m_IntraPeriod
                      << ": " << vvenc_get_last_error( enc ) << std::endl;
          vvenc_YUVBuffer_free( input, true );
          vvenc_accessUnit_free( au, true );
          const int closeError = vvenc_encoder_close( enc );
          if( closeError )
            std::cerr << "QPA history EOF close failed frames=" << frames << " GOP=" << gopSize << " intra=" << intraPeriod
                      << " tiles=" << tileColumns << " threads=" << threads << " error=" << closeError << std::endl;
          failed |= closeError != 0;
          if( failed ) return -1;
        }
      }
    }
  }
  return 0;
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
  settings.push_back(std::make_tuple( VVENC_OPT_TICKSPERSEC,  "900000") );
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

static int runEncoder( vvenc_config& c, uint64_t framesToEncode, bool emulateMissingFrames = false ) 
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
      yuvPicture->cts      = (c.m_TicksPerSecond > 0) ? (ctsOffset + (framesRcvd * c.m_TicksPerSecond * c.m_FrameScale / c.m_FrameRate)) : (ctsOffset + framesRcvd);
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
  testfunc( "checkSDKOnePassRCEof", &checkSDKOnePassRCEof, false );
  testfunc( "checkSDKMultiSliceIFPEof", &checkSDKMultiSliceIFPEof, false );
  testfunc( "checkSDKMultiSliceQpaHistoryEof", &checkSDKMultiSliceQpaHistoryEof, false );
  testfunc( "checkSDKHdrChromaQpMappingTables", &checkSDKHdrChromaQpMappingTables, false );
  return 0;
}


int testStringApiInterface()
{
  testfunc( "checkSDKStringApiDefault", &checkSDKStringApiDefault, false );
  testfunc( "checkSDKStringApiFractionalQP", &checkSDKStringApiFractionalQP, false );
  testfunc( "checkSDKStringApiInvalid", &checkSDKStringApiInvalid, true );
  testfunc( "checkSDKStringApiNoValue", &checkSDKStringApiNoValue, false );
  testRectSliceStringApi();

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

int testTimestamps()
{
  testfunc( "checkTimestampsDefault", &checkTimestampsDefault, false );
  testfunc( "checkTimestampsDefaultInvalid", &checkTimestampsInvalid, true );
  testfunc( "checkDtsDefault", &checkDtsDefault, false );
  testfunc( "checkCuTreeAccessUnits", &checkCuTreeAccessUnits, false );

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

