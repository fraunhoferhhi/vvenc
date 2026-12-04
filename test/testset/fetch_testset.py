#!/usr/bin/env python3
"""Common verification test set from open content: downloads chunks, converts them to raw YUV, checks MD5s.

Needs python3 (standard library only) and ffmpeg. Only the chunks are downloaded:
  - Y4M sources (Xiph): exact byte ranges, frames copied without conversion (MD5 independent of any tool).
  - PNG / TIFF sequences (Xiph): only the chunk's frames; each file is checked against Xiph's SHA256SUMS or
    SHA1SUMS, then ffmpeg converts RGB (8 or 16 bit) to Y'CbCr BT.709 limited range 4:2:0 10 bit.
  - Mezzanine files (Netflix ProRes HQ, Xiph JPEG 2000 IMF): ffmpeg seeks over HTTP (range requests) and
    decodes only the chunk; 4:2:2 10 bit is converted to 4:2:0 10 bit.
Every ffmpeg step runs with bitexact flags, so the MD5s should match for the same ffmpeg version. The MD5 file
records the ffmpeg version it was made with; with another version a mismatch in a converted sequence (not in a
Y4M one) points at the tool first.

Two sets: "short" (13 chunks of about 10 s, mostly 4K, for compression tests) and "long-rc" (7 sequences of 52-60 s
at about 1080p, for rate control tests).

Usage:
  fetch_testset.py [--set short|long-rc|all] --list
  fetch_testset.py --write-cfg                       (cfg/short/*.cfg, cfg/long-rc/*.cfg, sequences.csv in each)
  fetch_testset.py [--set S] [--dir DIR] [--only NAME[,NAME...]] [--jobs N] [--frames N] [--write-md5]
"""
import argparse, concurrent.futures as cf, hashlib, os, re, shutil, subprocess, sys, time, urllib.request
from fractions import Fraction

XIPH = "https://media.xiph.org"
NFLX = "https://s3.amazonaws.com/download.opencontent.netflix.com"
MERIDIAN_MXF = XIPH + "/video/derf/meridian/MERIDIAN_SHR_C_EN-XX_US-NR_51_LTRT_UHD_20160909_OV/MERIDIAN_SHR_C_EN-XX_US-NR_51_LTRT_UHD_20160909_OV_01.mxf"
SOL_MOV      = NFLX + "/SolLevante/sdr/SolLevante_SDR_UHD_24fps.mov"
CHIMERA_Y4M  = XIPH + "/video/derf/Chimera/Netflix_{}_4096x2160_60fps_10bit_420.y4m"
# Fraunhofer HHI 8K Berlin sequences (hhi.fraunhofer.de/8kberlin), the official UHD versions (SHM down-converter, v2)
BERLIN_UHD   = "https://datacloud.hhi.fraunhofer.de/public.php/dav/files/deqn7jQzBEZa8cp/SDR/UHD/{}_3840x2160_60fps_10bit_420.yuv"
# BerlinMix: one 4K clip cut from the seven sequences, shots of unequal length (cuts at 113, 160, 311, 330, 416, 474,
# 571), with alike cuts (the fountain from two views, green to green), a shot shorter than a GOP and a return to the
# first location; (sequence, first frame, frames)
BERLIN_HD    = "https://datacloud.hhi.fraunhofer.de/public.php/dav/files/deqn7jQzBEZa8cp/SDR/HD/{}_1920x1080_60fps_10bit_420.yuv"
# BerlinMix_Long (long-rc set): 60 s from the official HD versions, 14 shots of 44 to 509 frames; locations return later
# and continue where they left off (Bode Museum, Oberbaum, Subway, Tiergarten, Quadriga), the fountain returns from
# another position
BERLIN_MIX_LONG = [ ( "BodeMuseum", 0, 412 ), ( "OberbaumSpree", 0, 233 ), ( "NeptuneFountain2", 0, 97 ),
                    ( "NeptuneFountain3", 0, 385 ), ( "SubwayTree", 0, 151 ), ( "QuadrigaTree", 0, 509 ),
                    ( "TiergartenParkway", 0, 288 ), ( "NeptuneFountain2", 120, 44 ), ( "BodeMuseum", 412, 188 ),
                    ( "OberbaumSpree", 233, 367 ), ( "SubwayTree", 151, 449 ), ( "TiergartenParkway", 288, 312 ),
                    ( "QuadrigaTree", 509, 91 ), ( "NeptuneFountain3", 385, 74 ) ]
BERLIN_MIX   = [ ( "BodeMuseum", 0, 113 ), ( "OberbaumSpree", 150, 47 ), ( "NeptuneFountain2", 50, 151 ),
                 ( "NeptuneFountain3", 300, 19 ), ( "SubwayTree", 100, 86 ), ( "QuadrigaTree", 400, 58 ),
                 ( "TiergartenParkway", 250, 97 ), ( "BodeMuseum", 300, 29 ) ]

# name, kind, source, first frame (0-based in the source), frames, width, height, fps, bit depth of the output
# Licences: Meridian and Chimera (Xiph copies) (c) Netflix, CC BY-NC-ND 4.0; Sol Levante (c) Netflix, CC BY 4.0;
# Sintel, Big Buck Bunny, Tears of Steel (c) Blender Foundation, CC BY 3.0; 8K Berlin (BerlinMix) (c) Fraunhofer HHI,
# CC BY-NC-ND 4.0; crowd_run (SVT) from Xiph's derf collection. See the licence files next to the sources. An optional
# 10th field is an ffmpeg filter applied before the conversion (Tears of Steel: 4096x1714 cropped by one row at the top
# and bottom to 4096x1712, a multiple of 8; the long Meridian and Sol Levante: Lanczos downscaling to 1920x1080).
SEQUENCES = [
  # name                      kind      source                                   start  frames   W     H     fps                 bits  [pre-filter]
  ( "Meridian_Office",        "ffmpeg", MERIDIAN_MXF,                          9600,    600,   3840, 2160, Fraction(60000, 1001), 10 ),
  ( "Meridian_Beach",         "ffmpeg", MERIDIAN_MXF,                         22800,    600,   3840, 2160, Fraction(60000, 1001), 10 ),
  ( "SolLevante_Storm",       "ffmpeg", SOL_MOV,                               1300,    240,   3840, 2160, Fraction(24),          10 ),
  ( "SolLevante_Fire",        "ffmpeg", SOL_MOV,                               2300,    240,   3840, 2160, Fraction(24),          10 ),
  ( "Chimera_DrivingPOV",     "y4m",    CHIMERA_Y4M.format("DrivingPOV"),       300,    600,   4096, 2160, Fraction(60),          10 ),
  ( "Chimera_DinnerScene",    "y4m",    CHIMERA_Y4M.format("DinnerScene"),      300,    600,   4096, 2160, Fraction(60),          10 ),
  ( "Sintel_City",            "png",    XIPH + "/sintel/sintel-4k-png/{:08d}.png", 4201,    240,   4096, 1744, Fraction(24),          10 ),
  ( "Sintel_Dragon",          "png",    XIPH + "/sintel/sintel-4k-png/{:08d}.png", 13321,    240,   4096, 1744, Fraction(24),          10 ),
  ( "SintelTrailer",          "y4m",    XIPH + "/video/derf/y4m/sintel_trailer_2k_1080p24.y4m", 240, 480, 1920, 1080, Fraction(24),   8 ),
  ( "TearsOfSteel_Bridge",    "png",    XIPH + "/tearsofsteel/tearsofsteel-4k-tiff/graded_edit_{:05d}.tif", 6841, 240, 4096, 1712, Fraction(24), 10, "crop=4096:1712:0:1" ),
  ( "CrowdRun",               "y4m",    XIPH + "/video/derf/y4m/crowd_run_2160p50.y4m", 0, 500, 3840, 2160, Fraction(50),         8 ),
  ( "BerlinMix",              "mix",    [ ( BERLIN_UHD.format( q ), a, k ) for q, a, k in BERLIN_MIX ], 0, 600, 3840, 2160, Fraction(60), 10 ),
  ( "BigBuckBunny",           "png",    XIPH + "/BBB/BBB-1080-png/big_buck_bunny_{:05d}.png", 10081, 240, 1920, 1080, Fraction(24),  10 ),
]

FFMPEG = os.environ.get( "FFMPEG", "ffmpeg" )
SWS    = "bitexact+accurate_rnd+full_chroma_int"
DOWN   = "scale=1920:1080:flags=lanczos+" + SWS   # 3840x2160 4:2:2 to 1920x1080, before the 4:2:0 conversion

# long-rc: 52-60 s at about 1080p for rate control. Where a source has its own lower resolution version it is used as
# is (Sintel 2K, Tears of Steel 1080, Big Buck Bunny 1080, the Sintel trailer, HHI's HD Berlin files); only the 4K-only
# mezzanines (Meridian, Sol Levante) are downscaled here.
LONG_SEQUENCES = [
  # name                      kind      source                                   start  frames   W     H     fps                 bits  [pre-filter]
  ( "Meridian_Long",          "ffmpeg", MERIDIAN_MXF,                         10800,   3600,   1920, 1080, Fraction(60000, 1001), 10, DOWN ),
  ( "SolLevante_Long",        "ffmpeg", SOL_MOV,                               1000,   1440,   1920, 1080, Fraction(24),          10, DOWN ),
  ( "Sintel_Long",            "png",    XIPH + "/sintel/sintel-2k-png/{:08d}.png", 3601,   1440,   2048,  872, Fraction(24),          10 ),
  ( "TearsOfSteel_Long",      "png",    XIPH + "/tearsofsteel/tearsofsteel-1080bis-png/{:05d}.png", 10801, 1440, 1920, 800, Fraction(24), 10 ),
  ( "BigBuckBunny_Long",      "png",    XIPH + "/BBB/BBB-1080-png/big_buck_bunny_{:05d}.png", 8641, 1440, 1920, 1080, Fraction(24),  10 ),
  ( "SintelTrailer_Full",     "y4m",    XIPH + "/video/derf/y4m/sintel_trailer_2k_1080p24.y4m", 0, 1253, 1920, 1080, Fraction(24),   8 ),
  ( "BerlinMix_Long",         "mix",    [ ( BERLIN_HD.format( q ), a, k ) for q, a, k in BERLIN_MIX_LONG ], 0, 3600, 1920, 1080, Fraction(60), 10 ),
]
SETS = { "short": SEQUENCES, "long-rc": LONG_SEQUENCES }


def file_name( s ):
  name, _, _, _, frames, w, h, fps, bits = s[:9]
  f = f"{float( fps ):.2f}".rstrip( "0" ).rstrip( "." )
  return f"{name}_{w}x{h}_{f}fps_{bits}bit_420_{frames}f.yuv"


def frame_bytes( w, h, bits ):
  return w * h * 3 // 2 * ( 2 if bits > 8 else 1 )


def md5_of( path ):
  m = hashlib.md5()
  with open( path, "rb" ) as f:
    for b in iter( lambda: f.read( 1 << 24 ), b"" ):
      m.update( b )
  return m.hexdigest()


def run( cmd ):
  r = subprocess.run( cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True )
  if r.returncode != 0:
    raise RuntimeError( " ".join( cmd[:6] ) + " ...\n" + r.stderr[-2000:] )


def fetch_y4m( s, out ):
  """Frames start..start+n-1 of a Y4M file with fixed-size frames, by one HTTP range request; FRAME headers dropped."""
  _, _, url, start, n, w, h, _, bits = s[:9]
  head = urllib.request.urlopen( urllib.request.Request( url, headers={ "Range": "bytes=0-1023" } ) ).read()
  hdr_len = head.index( b"\n" ) + 1
  hdr = head[:hdr_len].decode().split()
  csp = [ t for t in hdr if t.startswith( "C" ) ]
  if head[hdr_len:hdr_len + 6] != b"FRAME\n" or f"W{w}" not in hdr or f"H{h}" not in hdr or ( csp and not csp[0].startswith( "C420" ) ) \
     or ( bits > 8 ) != bool( csp and csp[0].startswith( "C420p1" ) ):
    raise RuntimeError( "unexpected Y4M header: " + head[:hdr_len].decode() )
  fb  = frame_bytes( w, h, bits )
  fsz = fb + 6
  a   = hdr_len + start * fsz
  b   = a + n * fsz - 1
  req = urllib.request.Request( url, headers={ "Range": f"bytes={a}-{b}" } )
  with urllib.request.urlopen( req ) as r, open( out, "wb" ) as o:
    for i in range( n ):
      fr = r.read( 6 )
      if fr != b"FRAME\n":
        raise RuntimeError( f"frame {start + i}: no FRAME marker" )
      buf = r.read( fb )
      if len( buf ) != fb:
        raise RuntimeError( f"frame {start + i}: short read" )
      o.write( buf )


def fetch_mix( s, out ):
  """A clip cut from raw YUV files: each segment by one HTTP range request, copied without processing."""
  _, _, segments, _, n, w, h, _, bits = s[:9]
  fb   = frame_bytes( w, h, bits )
  left = n
  with open( out, "wb" ) as o:
    for url, start, k in segments:
      k = min( k, left )
      if k <= 0:
        break
      req = urllib.request.Request( url, headers={ "Range": f"bytes={start * fb}-{( start + k ) * fb - 1}",
                                                   "X-Requested-With": "XMLHttpRequest" } )   # Nextcloud public share
      with urllib.request.urlopen( req ) as r:
        if r.status != 206:
          raise RuntimeError( f"{url}: no range support (HTTP {r.status})" )
        got = 0
        for b in iter( lambda: r.read( 1 << 22 ), b"" ):
          o.write( b ); got += len( b )
      if got != k * fb:
        raise RuntimeError( f"{url}: {got} bytes, expected {k * fb}" )
      left -= k


def download( url, dst, tries=3 ):
  """One file by HTTP, written to dst.part and renamed when complete; retried with a growing pause."""
  for attempt in range( tries ):
    try:
      with urllib.request.urlopen( url, timeout=60 ) as r, open( dst + ".part", "wb" ) as o:
        shutil.copyfileobj( r, o, 1 << 20 )
      os.replace( dst + ".part", dst )
      return
    except OSError:
      if attempt == tries - 1:
        raise
      time.sleep( 2 ** attempt )


_sha_cache = {}
def sha256sums( url_pattern ):
  base = url_pattern.rsplit( "/", 1 )[0]
  if base not in _sha_cache:
    for name, algo in ( ( "SHA256SUMS.txt", "sha256" ), ( "SHA1SUMS.txt", "sha1" ) ):
      try:
        txt = urllib.request.urlopen( base + "/" + name ).read().decode()
      except Exception:
        continue
      _sha_cache[base] = ( algo, { l.split()[-1].lstrip( "*" ).split( "/" )[-1]: l.split()[0] for l in txt.splitlines() if l.strip() } )
      break
    else:
      raise RuntimeError( base + ": no SHA256SUMS.txt or SHA1SUMS.txt" )
  return _sha_cache[base]


def fetch_png( s, out, tmp, jobs ):
  """Frames of a PNG sequence (1-based numbering as on Xiph), checked against SHA256SUMS, converted by ffmpeg."""
  _, _, pattern, start, n, w, h, fps, bits = s[:9]
  pre = ( s[9] + "," ) if len( s ) > 9 else ""
  algo, sums = sha256sums( pattern )
  ext  = pattern.rsplit( ".", 1 )[1]
  os.makedirs( tmp, exist_ok=True )
  def one( i ):
    url  = pattern.format( start + i )
    dst  = os.path.join( tmp, f"{i:06d}.{ext}" )
    want = sums.get( url.rsplit( "/", 1 )[1] )
    for attempt in range( 3 ):
      if not os.path.exists( dst ):
        download( url, dst )
      got = hashlib.new( algo, open( dst, "rb" ).read() ).hexdigest()
      if want is None or got == want:
        return
      os.remove( dst )
    raise RuntimeError( f"{url}: {algo} mismatch" )
  with cf.ThreadPoolExecutor( jobs ) as ex:
    list( ex.map( one, range( n ) ) )
  pix = "yuv420p10le" if bits > 8 else "yuv420p"
  run( [ FFMPEG, "-v", "error", "-nostdin", "-y", "-flags", "+bitexact", "-framerate", str( fps ), "-start_number", "0",
         "-i", os.path.join( tmp, f"%06d.{ext}" ), "-frames:v", str( n ),
         "-vf", f"{pre}scale=w={w}:h={h}:out_color_matrix=bt709:out_range=tv:flags={SWS}",
         "-pix_fmt", pix, "-flags", "+bitexact", "-f", "rawvideo", out ] )
  shutil.rmtree( tmp )


MARGIN = 8   # frames fetched before and after a seeked chunk, to find its first frame by hash


KEY_FRAMES = 8   # the start key hashes this many frames: animation holds a drawing for several frames


def frame_md5( path, fb, i ):
  with open( path, "rb" ) as f:
    f.seek( i * fb )
    return hashlib.md5( f.read( fb ) ).hexdigest()


def start_key( frame_md5s ):
  """MD5 over the MD5s of KEY_FRAMES consecutive frames: identifies where a chunk starts."""
  return hashlib.md5( "".join( frame_md5s[:KEY_FRAMES] ).encode() ).hexdigest()


def fetch_ffmpeg( s, out, first_md5 ):
  """Frames start..start+n-1 of a remote intra-only mezzanine file. ffmpeg seeks by range requests, but where a seek
  lands can differ by a frame (ffmpeg version, container), so MARGIN frames more are fetched on both sides and the
  chunk starts where the reference's start key matches (testset.md5, first=: the MD5s of its first KEY_FRAMES frames). Without a reference
  (the reference run) it starts at the nominal position. Returns a status for the report."""
  _, _, url, start, n, w, h, fps, bits = s[:9]
  pre = ( s[9] + "," ) if len( s ) > 9 else ""
  m0  = min( MARGIN, start )
  a   = start - m0
  # MOV: accurate seek half a frame before frame a. MXF: ffmpeg's accurate seek lands +-1 frame off on this file, the
  # plain index seek a quarter frame into frame a is exact there; the hash check covers either way.
  mxf = url.lower().endswith( ".mxf" )
  if mxf: ss = ( Fraction( a ) + Fraction( 1, 4 ) ) / fps
  else:   ss = ( Fraction( a ) - Fraction( 1, 2 ) ) / fps if a > 0 else Fraction( 0 )
  pix = "yuv420p10le" if bits > 8 else "yuv420p"
  raw = out + ".margin"
  run( [ FFMPEG, "-v", "error", "-nostdin", "-y", "-flags", "+bitexact" ] + ( [ "-noaccurate_seek" ] if mxf else [] ) +
       [ "-ss", f"{float( ss ):.6f}", "-i", url,
         "-frames:v", str( n + m0 + MARGIN ), "-an", "-fps_mode", "passthrough", "-vf", f"{pre}scale=w={w}:h={h}:flags={SWS}",
         "-pix_fmt", pix, "-flags", "+bitexact", "-f", "rawvideo", raw ] )
  fb    = frame_bytes( w, h, bits )
  avail = os.path.getsize( raw ) // fb
  idx, status = m0, "nominal start (no reference)"
  if first_md5:
    cand  = range( min( avail - n + 1, m0 + MARGIN + 1 ) )
    fm    = [ frame_md5( raw, fb, i ) for i in range( min( avail, cand[-1] + KEY_FRAMES + 1 ) ) ]
    found = [ i for i in cand if start_key( fm[i:] ) == first_md5 ]
    if found:
      idx    = found[0]
      status = "first frame found" + ( "" if idx == m0 else f" {idx - m0:+d} frames from the nominal position" )
    else:
      status = "FIRST FRAME NOT FOUND within the margin: decoder or conversion output differs, nominal start used"
  if idx + n > avail:
    raise RuntimeError( f"{raw}: {avail} frames, need {idx + n}" )
  with open( raw, "rb" ) as r, open( out, "wb" ) as o:
    r.seek( idx * fb )
    for _ in range( n ):
      o.write( r.read( fb ) )
  os.remove( raw )
  return status


def level( w, h, fps ):
  """The lowest VVC level (main tier) whose picture size and luma sample rate cover the sequence."""
  for lv, size, rate in ( ( "4.1", 2228224, 133693440 ), ( "5", 8912896, 267386880 ), ( "5.1", 8912896, 534773760 ),
                          ( "5.2", 8912896, 1069547520 ), ( "6.1", 35651584, 2139095040 ) ):
    if w * h <= size and w * h * fps <= rate:
      return lv
  return "6.2"


def write_cfg( seqs, cfg_dir ):
  """One vvencFFapp sequence configuration per chunk (as vvenc's cfg/sequence.cfg), plus sequences.csv."""
  os.makedirs( cfg_dir, exist_ok=True )
  rows = [ "name,file,width,height,fps_num,fps_den,bit_depth,frames,source,first_source_frame" ]
  for s in seqs:
    name, kind, src, start, n, w, h, fps, bits = s[:9]
    fn = file_name( s )
    if kind == "mix":
      cuts, pos = [], 0
      for _, _, k in src[:-1]:
        pos += k; cuts.append( str( pos ) )
      desc = "cut from " + ", ".join( f"{u.split( '/' )[-1].split( '_' )[0]} {a}..{a + k - 1}" for u, a, k in src ) + "; cuts at " + " ".join( cuts ) + "; BT.2020 SDR"
      src, start = "mix", 0
    else:
      desc = f"frames {start}..{start + n - 1} of " + src.split( "/" )[-1].replace( "{:08d}", "#" ).replace( "{:05d}", "#" )
    with open( os.path.join( cfg_dir, name + ".cfg" ), "w" ) as f:
      f.write( f"""# {name}: {desc}
#======== File I/O ===============
InputFile                     : {fn}
InputBitDepth                 : {bits}
InputChromaFormat             : 420
FrameRate                     : {fps.numerator}
FrameScale                    : {fps.denominator}
FrameSkip                     : 0
SourceWidth                   : {w}
SourceHeight                  : {h}
FramesToBeEncoded             : {n}

Level                         : {level( w, h, fps )}
""" )
    rows.append( f"{name},{fn},{w},{h},{fps.numerator},{fps.denominator},{bits},{n},{src},{start}" )
  with open( os.path.join( cfg_dir, "sequences.csv" ), "w" ) as f:
    f.write( "\n".join( rows ) + "\n" )


def ffmpeg_version():
  try:
    return subprocess.run( [ FFMPEG, "-version" ], stdout=subprocess.PIPE, text=True ).stdout.splitlines()[0]
  except Exception:
    return "ffmpeg not found"


def main():
  ap = argparse.ArgumentParser( description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter )
  ap.add_argument( "--set", default="short", choices=[ "short", "long-rc", "all" ] )
  ap.add_argument( "--dir", default="." )
  ap.add_argument( "--only", default="" )
  ap.add_argument( "--jobs", type=int, default=8, help="parallel PNG downloads" )
  ap.add_argument( "--frames", type=int, default=0, help="override the chunk length (quick tests; MD5s will not match)" )
  ap.add_argument( "--list", action="store_true" )
  ap.add_argument( "--write-cfg", action="store_true", help="write cfg/<name>.cfg (vvencFFapp) and cfg/sequences.csv, then stop" )
  ap.add_argument( "--write-md5", action="store_true", help="write testset.md5 from the files made (reference run)" )
  a = ap.parse_args()

  pool = SEQUENCES + LONG_SEQUENCES if a.set == "all" else SETS[a.set]
  seqs = [ s for s in pool if not a.only or s[0] in a.only.split( "," ) ]
  if a.frames:
    seqs = [ s[:4] + ( a.frames, ) + s[5:] for s in seqs ]
  if a.write_cfg:
    for name, lst in SETS.items():
      write_cfg( lst, os.path.join( os.path.dirname( os.path.abspath( __file__ ) ), "cfg", name ) )
      print( f"wrote {len( lst )} configurations to cfg/{name}" )
    return
  if a.list:
    tot = 0
    for s in seqs:
      gb = frame_bytes( s[5], s[6], s[8] ) * s[4] / 1e9; tot += gb
      print( f"{file_name( s ):58s} {s[1]:6s} start {s[3]:6d}  {gb:6.2f} GB" )
    print( f"total {tot:.1f} GB" )
    return

  os.makedirs( a.dir, exist_ok=True )
  md5file = os.path.join( os.path.dirname( os.path.abspath( __file__ ) ), "testset.md5" )
  ref = {}
  if os.path.exists( md5file ):
    for l in open( md5file ):
      if l.strip() and not l.startswith( "#" ):
        t = l.split()
        ref[t[1]] = ( t[0], t[2][len( "first=" ):] if len( t ) > 2 else None )

  results, bad = [], 0
  for s in seqs:
    out = os.path.join( a.dir, file_name( s ) )
    t0  = time.time()
    if os.path.exists( out ) and os.path.getsize( out ) == frame_bytes( s[5], s[6], s[8] ) * s[4]:
      print( f"{file_name( s )}: exists" )
    else:
      part = out + ".part"
      print( f"{file_name( s )}: fetching ({s[1]}) ...", flush=True )
      if   s[1] == "y4m":    fetch_y4m( s, part )
      elif s[1] == "png":    fetch_png( s, part, out + ".png.tmp", a.jobs )
      elif s[1] == "mix":    fetch_mix( s, part )
      elif s[1] == "ffmpeg": print( "  " + fetch_ffmpeg( s, part, ref.get( file_name( s ), ( None, None ) )[1] ), flush=True )
      size = os.path.getsize( part )
      if size != frame_bytes( s[5], s[6], s[8] ) * s[4]:
        raise RuntimeError( f"{part}: {size} bytes, expected {frame_bytes( s[5], s[6], s[8] ) * s[4]}" )
      os.replace( part, out )
    h  = md5_of( out )
    hf = start_key( [ frame_md5( out, frame_bytes( s[5], s[6], s[8] ), i ) for i in range( min( KEY_FRAMES, s[4] ) ) ] )
    ok = ref.get( file_name( s ), ( None, None ) )[0]
    st = "no reference" if ok is None else ( "OK" if ok == h else "MISMATCH" )
    bad += st == "MISMATCH"
    results.append( ( h, file_name( s ), hf ) )
    print( f"  {h}  {st}  ({time.time() - t0:.0f} s)", flush=True )

  if a.write_md5:
    # merged with the entries already there, so the sets can be made in separate runs
    merged = { fn: ( h, hf ) for fn, ( h, hf ) in ref.items() }
    for h, n, hf in results:
      merged[n] = ( h, hf )
    order = [ file_name( s ) for s in SEQUENCES + LONG_SEQUENCES ]
    with open( md5file, "w" ) as f:
      f.write( f"# {ffmpeg_version()}\n" )
      f.write( "# <MD5 of the file>  <file>  first=<start key: MD5 over the MD5s of its first 8 frames, where a seeked chunk starts>\n" )
      for n in sorted( merged, key=lambda x: order.index( x ) if x in order else len( order ) ):
        f.write( f"{merged[n][0]}  {n}  first={merged[n][1]}\n" )
    print( "wrote", md5file )
  print( f"{len( results )} sequences, {bad} MD5 mismatches ({ffmpeg_version()})" )
  sys.exit( 1 if bad else 0 )


if __name__ == "__main__":
  main()
