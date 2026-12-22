  OutRun 60Hz (7-Mode Edition) — Apple II
  A 60Hz pseudo-3D OutRun-style racing game and video-mode showcase for the Apple II family, written in pure 6502
  assembly with zero external build dependencies.
  (confession: I was an Apple ][ programmer back in the day but I didn't know half of what AI helped me with on this, and still don't. ;)

  Video Modes (1–7 or V to cycle)
  All 7 combinations of Text, Lo-Res, and Hi-Res in a single executable (default: LO/HI):
   Key          │ HUD Badge    │ Description
  ──────────────┼──────────────┼────────────────────────────────────────────────────────────────────────────────────────
   1            │ V:TEXT       │ Pure Text Page 1 (ASCII graphics)
   2            │ V:LORES      │ Pure Lo-Res Page 2
   3            │ V:HIRES      │ Pure Hi-Res Page 1
   4            │ V:TXT/LO     │ 60Hz flip: Text Page 1 ↔ Lo-Res Page 2
   5            │ V:TXT/HI     │ 60Hz flip: Text Page 1 ↔ Hi-Res Page 1
   6            │ V:LO/HI      │ 60Hz flip: Lo-Res Page 2 ↔ Hi-Res Page 1 (default)
   7            │ V:LH/HI      │ Mid-screen raster split: top rows 0–13 flip LO/HI; bottom rows 14–19 stay solid Hi-Res

  Features & Controls

  • Gameplay: Pseudo-3D scrolling road with curves, roadside palms, traffic cars with scaling and lane avoidance (when
  player < 60 MPH), checkpoint arches & banners with +16 SEC bonus, brake lights, crash flash, score/stage/timer HUD,
  title & game-over plaques (with bold Hi-Res font), and a 3.0s idle screensaver.
  • Audio: VBL-safe 1-bit speaker engine sound, crash noise, and checkpoint arpeggio (M to mute).
  • Controls:
      • W / S — Accelerate / Brake
      • A / D — Steer Left / Right
      • V — Cycle video mode (1–7 select directly)
      • C — Toggle HBL colorburst keepalive for TXT/LO (default OFF)
      • F — Toggle solid / non-flicker mode
      • P — Toggle Keyboard / Joystick-Paddle mode
      • M — Mute / unmute audio
      • Space / Return — Start / Restart
      • Q — Quit cleanly back to BASIC ($E000)


  Supported Hardware

  48K RAM, pure 6502 (no 65C02 opcodes), uppercase-safe Apple II ASCII, auto-detects machine at boot:

  • Apple ][ / ][+ (IS_IIE = 0): Cycle-accurate floating-bus VBL sync via $C053 (MIXSET) watching screen-hole sentinels
  ($5A / $7F), relocated to $4000+ with $1400–$1BFF zeroed to avoid the Rev 4 A12=1 floating-bus quirk. Supports all 7
  modes (including LH/HI split).
  • Apple //e (IS_IIE = 1): Hardware RDVBL ($C019) sync. Auto-probes floating bus (HAS_FB) so emulators without floating
  bus safely skip KEEPALIVE_COLORBURST and the LH/HI split. Supports C keepalive in TXT/LO and zero-miss RDVBL-locked
  LH/HI split.
  • Apple //c / //c+ (IS_IIE = 2): Latched $C019 VBL sync (cleared with $C070); LH/HI split counts 181 scanlines from
  the V=192 latch.
  • Apple IIgs [untested by me] (IS_IIE = 3): Inverted hardware RDVBL ($C019) sync with ROM 01/00 2.8 MHz shadowing support (drops to 1.
  023 MHz for paddle, audio, and LH/HI split delay).
  • Some emulators (but not all), e.g., https://www.scullinsteel.com/apple/e#https://tynbendad.github.io/apple2/outrun/outrun_7mode.dsk

  Key Technical Techniques

  • 8-phase VBL-locked pipeline: Splits physics, road projection, mountains, rows, overlays, audio, and paddle reads
  across 8 VBL-locked 60Hz phases (7.5 FPS game updates).
  • Luminance-matched LO/HI palette: Halftoned Hi-Res sky/dirt and blended curbs/palms/cars/Ferrari minimize 60Hz
  contrast swing; continuous TXTCLR keeps NTSC colorburst locked.
  • Screen-hole VBL & floating-bus hygiene: Places invisible $5A / $7F sentinels in Text, Lo-Res, and Hi-Res screen
  holes; restores Page 1 holes cleanly on exit.
  • Optional HBL colorburst keepalive (C): In TXT/LO on ][/][+///e (with floating bus), toggles TXTSET/TXTCLR on exact
  65-cycle scanlines to keep NTSC composite colorburst alive during the Text frame.
  • Mid-screen raster split (LH/HI): Switches TXTPAGE1 + HIRES right at row 14 (V=112) on odd frames so close traffic
  and the player car stay solid, zero-flicker Hi-Res.
  • Clean live mode switching: SYNC_MODE_CHANGE resets and rebuilds all active buffers (Text P1, Lo-Res P2, HGR1) on
  mode switches to prevent stale artifacts.

  Disk Images & Build

  • outrun_7mode.dsk — 16-sector Disk II image with 2-stage bootloader (boot0 + boot1 with live track/sector progress at
  $0400/$0401)
  • outrun_7mode.d13 — 13-sector Disk II image (for original P5 controllers)
  • outrun_7mode.woz — Triple-boot WOZ 2.0 image (13-sec 341-0009, DOS 3.3 BOOT13, and 16-sec 341-0027)
  • Source & builder: outrun_7mode.txt, build_and_verify_outrun_7mode.py (10,818 bytes at $4000–$6A41)
