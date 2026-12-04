# Open-content verification test set

Two sets from openly available films and test sequences, for comparing encoder results on the same input:
- **short:** 13 chunks of about 10 s, mostly 4K, for compression tests.
- **long-rc:** 7 sequences of 52-60 s at about 1080p, for rate control tests.

This directory holds no video: `fetch_testset.py` downloads the chunks from their original sources, converts them
to raw YUV 4:2:0, and checks each file against the reference MD5s in `testset.md5`.

## Quick start

Requirements: Python 3.8+ (standard library only), `curl` and `ffmpeg` in the PATH (or `FFMPEG=/path/to/ffmpeg`).
The reference MD5s were made with **ffmpeg 6.1.1**. Linux, macOS and Windows should work.

```
python3 fetch_testset.py --list                              # the short set, file names and sizes
python3 fetch_testset.py --dir /data/testset                 # download, convert and check the short set (113 GB)
python3 fetch_testset.py --set long-rc --dir /data/testset   # the long-rc set (81 GB)
python3 fetch_testset.py --set all --dir /data/testset       # both
python3 fetch_testset.py --dir /data/testset --only CrowdRun,BigBuckBunny
```

Runs can be resumed: finished files are kept and checked again, so an interrupted run only redoes the unfinished
sequence. The run ends with `N sequences, 0 MD5 mismatches` when everything is identical to the reference.

Encoding with the configuration files, from the repository root (vvencFFapp; `-i` gives the path to the YUV file):

```
vvencFFapp -c cfg/randomaccess_medium.cfg -c test/testset/cfg/short/CrowdRun.cfg -i /data/testset/CrowdRun_3840x2160_50fps_8bit_420_500f.yuv -q 32 -b out.266
```

`cfg/short/` and `cfg/long-rc/` hold one configuration per sequence; `sequences.csv` in each lists the same parameters
(size, frame rate, bit depth, frames, source and first source frame) for scripts.

## Results for contributions

The set serves as a common reference for cross-checking and aligning results (a small VVenC CTC):
- **Changes not related to rate control:** results on the short set, QP 22, 27, 32 and 37, against the master the
  change is based on (BD-rate for Y, U, V and the encoding and decoding times).
- **Rate control changes:** results on the long-rc set, at target bitrates covering the same quality range.

State the preset, the number of threads and the machine. Any extra results (other presets, other sequences, subjective
checks) are welcome; the set is there so that the same numbers can be reproduced elsewhere.

## The short set

| Sequence | Size | fps | Bits | Frames | Source (first frame) | Content |
|---|---|---|---|---|---|---|
| Meridian_Office | 3840x2160 | 59.94 | 10 | 600 | Meridian SDR IMF, JPEG 2000 4:2:2 (9600) | shot / reverse shot, smoke, light through blinds, grain |
| Meridian_Beach | 3840x2160 | 59.94 | 10 | 600 | same (22800) | stormy beach: waves, clouds, cuts |
| SolLevante_Storm | 3840x2160 | 24 | 10 | 240 | Sol Levante SDR master, ProRes HQ 4:2:2 (1300) | anime, saturated colours, fast cuts |
| SolLevante_Fire | 3840x2160 | 24 | 10 | 240 | same (2300) | fire, particles |
| Chimera_DrivingPOV | 4096x2160 | 60 | 10 | 600 | Netflix Chimera, Y4M (300) | fast motion |
| Chimera_DinnerScene | 4096x2160 | 60 | 10 | 600 | Netflix Chimera, Y4M (300) | low light, noise |
| Sintel_City | 4096x1744 | 24 | 10 | 240 | Sintel 4K PNG (4201) | city chase |
| Sintel_Dragon | 4096x1744 | 24 | 10 | 240 | Sintel 4K PNG (13321) | dragon fight in a dark cave, fire |
| SintelTrailer | 1920x1080 | 24 | 8 | 480 | Sintel trailer, Y4M (240) | trailer, many cuts |
| TearsOfSteel_Bridge | 4096x1712 | 24 | 10 | 240 | Tears of Steel 4K 16-bit TIFF (6841) | live action with CG, canal bridge |
| CrowdRun | 3840x2160 | 50 | 8 | 500 | SVT crowd_run 2160p50, Y4M (0, the whole clip) | dense motion |
| BerlinMix | 3840x2160 | 60 | 10 | 600 | Fraunhofer HHI 8K Berlin, official UHD versions, 8 shots | scene cuts at 113, 160, 311, 330, 416, 474, 571 (see below) |
| BigBuckBunny | 1920x1080 | 24 | 10 | 240 | Big Buck Bunny 1080p PNG (10081) | action finale |

All are SDR, 4:2:0, limited range, BT.709, except BerlinMix, which is BT.2020 (the colour space of its sources). Frame numbers are those of the source: 0-based for video files and Y4M,
the file numbers for image sequences.

## The long-rc set

| Sequence | Size | fps | Bits | Frames | Source (first frame) | Content |
|---|---|---|---|---|---|---|
| Meridian_Long | 1920x1080 | 59.94 | 10 | 3600 (60 s) | Meridian SDR IMF (10800), downscaled from 4K | office scene into the car and rain: dialogue cuts, smoke, grain |
| SolLevante_Long | 1920x1080 | 24 | 10 | 1440 (60 s) | Sol Levante SDR master (1000), downscaled from 4K | anime: forest, storm, wave, fire; many cuts |
| Sintel_Long | 2048x872 | 24 | 10 | 1440 (60 s) | Sintel 2K PNG (3601) | city chase |
| TearsOfSteel_Long | 1920x800 | 24 | 10 | 1440 (60 s) | Tears of Steel 1080 PNG (10801) | lab, explosions, robots |
| BigBuckBunny_Long | 1920x1080 | 24 | 10 | 1440 (60 s) | Big Buck Bunny 1080p PNG (8641) | forest action |
| SintelTrailer_Full | 1920x1080 | 24 | 8 | 1253 (52 s) | Sintel trailer Y4M, the whole trailer | titles, many cuts |
| BerlinMix_Long | 1920x1080 | 60 | 10 | 3600 (60 s) | HHI 8K Berlin, official HD versions, 14 shots | shots of 44 to 509 frames; locations return later |

Where a source offers its own lower-resolution version, that version is used as is: Sintel 2K, Tears of Steel 1080,
Big Buck Bunny 1080, the Sintel trailer, and HHI's HD Berlin files (made by HHI with the SHM down-converter from the UHD
version). Meridian and Sol Levante exist only in 4K, so ffmpeg downscales them to 1920x1080 (Lanczos, bitexact) before
the 4:2:0 conversion.

BerlinMix_Long shots (source frames): BodeMuseum 0-411, OberbaumSpree 0-232, NeptuneFountain2 0-96, NeptuneFountain3
0-384, SubwayTree 0-150, QuadrigaTree 0-508, TiergartenParkway 0-287, NeptuneFountain2 120-163, BodeMuseum 412-599,
OberbaumSpree 233-599, SubwayTree 151-599, TiergartenParkway 288-599, QuadrigaTree 509-599, NeptuneFountain3 385-458.

## How the files are made, and what the MD5s cover

- **Y4M sources** (Chimera, Sintel trailer, crowd_run): one HTTP range request for exactly the chunk's frames, copied
  without any processing. These MD5s do not depend on any tool.
- **BerlinMix**: cut from HHI's raw UHD files (made by HHI from the 8K originals with the SHM down-converter, v2), one
  range request per shot, copied without processing, so its MD5 does not depend on any tool either. The shots:
  BodeMuseum 0-112, OberbaumSpree 150-196, NeptuneFountain2 50-200, NeptuneFountain3 300-318, SubwayTree 100-185,
  QuadrigaTree 400-457, TiergartenParkway 250-346, BodeMuseum 300-328 (source frames). The shots have unequal lengths
  and include similar-looking cuts (the fountain from two angles, green to green), a 19-frame shot shorter than a GOP,
  and a return to the first location.
- **Image sequences** (Sintel, Big Buck Bunny, Tears of Steel): only the chunk's frames are downloaded, and each file
  is checked against the SHA256SUMS / SHA1SUMS published next to it. ffmpeg (bitexact) converts RGB (8 bit; 16 bit for
  Tears of Steel) to Y'CbCr BT.709 limited range, 4:2:0, 10 bit. Tears of Steel (4096x1714) is cropped by one row at the
  top and one at the bottom to 4096x1712.
- **Mezzanine files** (Meridian, Sol Levante): ffmpeg seeks in the remote file (range requests) and decodes only the
  chunk; 4:2:2 10 bit is converted to 4:2:0 10 bit (bitexact). A seek may land a frame off, depending on the container
  and the ffmpeg version, so 8 frames more are fetched on each side. The chunk starts where the start key matches:
  `first=` in `testset.md5`, an MD5 over the MD5s of the first 8 frames.

If an MD5 differs:
- **Y4M source:** the download is damaged. Delete the file and run again.
- **Converted source with a different ffmpeg version:** the conversion is the likely cause, so use ffmpeg 6.1.1.
  For a mezzanine file, the run says so explicitly: `FIRST FRAME NOT FOUND` means the decoded frames themselves differ,
  not where the seek landed.

## Effort

Short set: downloads are about 71 GB, about 2 h at 100 Mbit/s:

| Sequences | Download | Note |
|---|---|---|
| Chimera, 2 × 600 frames | 32 GB | raw 4K |
| Tears of Steel | 10 GB | 16-bit TIFF |
| crowd_run | 6 GB | |
| BerlinMix | 15 GB | the HHI datacloud delivers about 6.6 MB/s, so about 40 min |
| Meridian | 2.6 GB | JPEG 2000 decoding at about 3 frames/s |
| Sol Levante | 1.3 GB | |
| Sintel (two chunks), Sintel trailer, Big Buck Bunny | 4 GB | |

The YUV files take 113 GB.

Long-rc set: about 40 GB of downloads and 81 GB of YUV:
- **Meridian_Long:** decoding its 3600 JPEG 2000 frames at 4K is the slowest step, 20-60 min. It needs about 22 GB
  of extra space while running, for the chunk plus its margin.
- **BerlinMix_Long:** 22 GB from the HHI datacloud, about 1 h.
- **The rest:** about 15 GB, about 30 min.

`--write-md5` adds to `testset.md5` instead of replacing it, so the two sets can be made in separate runs.

## Licences and attribution

This package contains no video content. Each user downloads the material from its source under the source's licence.

| Material | Licence | Attribution |
|---|---|---|
| Meridian (Xiph copy) | CC BY-NC-ND 4.0, see `license.txt` next to the IMF | © Netflix, Inc. |
| Chimera (Xiph copies) | CC BY-NC-ND 4.0, see `Netflix_*_Copyright.txt` | © Netflix, Inc. |
| Sol Levante | CC BY 4.0, Netflix Open Content (opencontent.netflix.com) | © Netflix, Inc. / Production I.G |
| Sintel, Big Buck Bunny, Tears of Steel | CC BY 3.0 | (CC) Blender Foundation, durian / peach / mango.blender.org |
| crowd_run | SVT test sequence, distributed for research via VQEG / Xiph (see Xiph's readme) | SVT |
| 8K Berlin (BerlinMix) | CC BY-NC-ND 4.0, see `Copyright.txt` in the share | © Fraunhofer HHI, author Björn Kowalewsky |

The non-commercial (NC) and no-derivatives (ND) terms apply to Meridian, Chimera and BerlinMix. Check that your use is covered,
and do not redistribute the generated YUV files of these three.
