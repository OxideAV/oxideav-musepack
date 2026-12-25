# oxideav-musepack

[![CI](https://github.com/OxideAV/oxideav-musepack/actions/workflows/ci.yml/badge.svg)](https://github.com/OxideAV/oxideav-musepack/actions/workflows/ci.yml) [![crates.io](https://img.shields.io/crates/v/oxideav-musepack.svg)](https://crates.io/crates/oxideav-musepack) [![docs.rs](https://docs.rs/oxideav-musepack/badge.svg)](https://docs.rs/oxideav-musepack) [![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Pure-Rust Musepack (SV7 + SV8) audio codec for the
[oxideav](https://github.com/OxideAV/oxideav-workspace) framework.

## Status

**Clean-room rebuild in progress.** This `master` branch is a fresh
orphan; the prior implementation was retired alongside the 2026-05-06
docs audit, which found that the source-of-record trace document did
not satisfy clean-room separation. The crate is being grown back up
against the staged structural spec at
`docs/audio/musepack/musepack-sv7-sv8-spec.md` plus the numeric tables
under `docs/audio/musepack/tables/` (CSV + `.meta` sidecars, extracted
facts-only per the *Feist v. Rural* exception).

**Round 390: the SV7 decoder is externally validated and registered.**
The SV7 fixture corpus staged at `docs/audio/musepack/fixtures/`
(four independent mppenc 1.16 streams + FFmpeg `mpc7` PCM oracles,
imported under `tests/fixtures/sv7/`) pinned every fact the file layer
previously carried as a GAP knob, and several it had wrong:

- **wire framing** — every frame body is preceded by a **20-bit
  bit-length prefix**, and an **11-bit last-frame-samples trailer**
  (equal to header field 14) follows the final body; the decoder
  verifies every frame against its bit budget and fails loud;
- **frame-body syntax** — four sequential band-major/channel-minor
  passes (`Res` header → SCFI → DSCF → samples), not the whole-channel
  sweep previously implemented;
- **SCF[0] reference** — per-band per-channel memory (the same
  subband's previous-frame `SCF[2]`), not the within-frame chain;
- **absolute reconstruction** — `level × C[Res+1] ×
  SCF_STEP_RATIO^(scf−1)` directly in the s16 domain (anchor = unity
  at index 1);
- **M/S undo** — `L = M + S`, `R = M − S`, no normalisation.

Result: all four corpus streams decode end-to-end with every one of
their 72 frames bit-budget-exact and PCM within **±1 LSB of the FFmpeg
oracle** (~75–88 % bit-exact; the residue is the oracle's f32 DSP vs
this crate's f64 synthesis) — pinned as CI conformance gates
(`tests/sv7_corpus.rs`). The **encode side is wire-symmetric with
mppenc itself**: re-encoding the parsed structure of the corpus frames
reproduces the reference encoder's bytes exactly
(`tests/sv7_corpus_reencode.rs`). The decoder is wired into the
**`oxideav-core` registry** (`registry::register` /
`oxideav_core::register!`) with a directly-callable
`registry::make_decoder` factory. (The SV8 path has since been closed
and corpus-validated at absolute loudness — round 419, below.)
~775 lib tests + the corpus integration gates; per-round detail lives
in `CHANGELOG.md` `[Unreleased]`. **No open decode or encode gap is
tracked**: the §2.6 chain, CNS (waveform-conformant), the seek layer
(incl. §9.2 decoder-side thinning), tag pass-through, the from-PCM
encoders for both generations (flat + SMR quality-ladder allocation),
and the dual-API registry surface (typed encoder options, both
generations) are all closed; the remaining decode residue is the
±1 LSB f64-vs-f32 synthesis rounding against the reference oracles.

**Round 405: CNS / PNS validated on the wire.** The freshly staged
`cns-pns` fixture (mppenc 1.16 `--pns 1.0`; 215 noise-band instances
across 18 of 20 frames) exercises Clear Noise Substitution for the
first time. All 20 frames decode **bit-budget-exact**, proving the
r390 convention that `Res == -1` bands take part in the SCFI + DSCF
scalefactor passes (spec §5.2/§5.3 + erratum E1) while reading zero
sample-pass bits; frame 0 (CNS-free) matches the FFmpeg oracle within
±1 LSB, and the stream-level **PNS flag in the version byte**
(`MP+ 0x17`) is parsed/encoded end-to-end
(`Sv7HeaderFields::pns`); re-encoding the parsed structure
reproduces mppenc's bytes exactly through the full content — the
encoder's CNS arm is wire-symmetric too. The noise-bearing frames are
gated
**statistically** (global corr 0.776, `tests/sv7_cns_corpus.rs`): the
oracle's noise *waveform* is not reproducible from the staged
generator facts — matched-filter searches over the staged two-LFSR
stream (30 000 offsets × strides × groupings × reset hypotheses) find
nothing above the noise floor while self-validation spikes at the true
offset, and the oracle's noise residual is ~2× the staged
`C[0]`-scaled amplitude — so a per-sample noise comparison needs a
staged oracle whose CNS generator matches the spec's (reported as a
docs gap). The staged docs round (`0f1b6a2`) also folded the r390
empirical wire facts into the spec itself: §1.1 now documents the
20-bit prefix / four band-major passes / 11-bit trailer, and erratum
E1 records the temporal `SCF[0]` predictor — module docs now cite
those sections as source-of-record.

**Round 419: SV8 decode is closed and externally validated — stereo,
mono, multi-packet, absolute loudness.** The first real SV8 corpus
(`tests/fixtures/sv8/`: the five staged SV7 fixtures losslessly
transcoded with the reference `mpc2sv8` tool, plus fresh `mpcenc`
streams — all black-box producers) pinned the whole real-stream frame
layout the synthetic-only rounds could not reach, and corrected three
sample-arm conventions (escape composition, sparse-bitmap orientation,
keyframe `Max_used_Band` code space). The pinned layout
(`sv8_stereo_frame`): per frame, `Max_used_Band` (keyframe log code /
non-key `Bands` delta), the §6.2 band-resolution walk top-down with
the two channels interleaved per band, the §6.2 M/S bitmap over
non-zero bands (mask MSB = lowest band), then three band-major passes
ascending — SCFI (joint packed, CNS participates), DSCF (temporal
per-band per-channel `SCF[2]` memory; absolute base on key frame or
first use), samples. Every frame body codes **two channels** even in a
mono stream (the `SH` channel count selects the output shape); every
`AP` packet opens with a key frame and resets the SCF memory. The
absolute reconstruction is the SV7-shared corpus-pinned law. Result:
all 92 transcoded-corpus frames decode structurally identical to their
SV7 ground truth, the transcodes' f64 PCM is **bit-identical** to the
SV7 decodes (the §3.6 lossless relationship, gated oracle-free), and
every non-CNS stream — including the 77-frame two-packet stream and
the mono stream — decodes **100% within ±1 LSB of the FFmpeg `mpc8`
oracle** (~75–88% bit-exact, the f64-vs-f32 synthesis residue). The
CNS transcode carries the same oracle-noise-waveform limitation as its
SV7 sibling (filed docs gap) and is gated on its noise-free first
frame + correlation + the transcode-identity gate
(`tests/sv8_corpus.rs`). `decode_mpc_stream` now routes both
generations knob-free at absolute loudness. The round also grew the
**SV8 encode side** (`sv8_huffman_encode` + `sv8_stereo_frame_encode`,
the exact inverse of the pinned frame-body decode): re-encoding the
decoded structure of **every corpus `AP` packet reproduces the
reference producers' bytes exactly** (`tests/sv8_corpus_reencode.rs`)
— the SV8 frame-body layer is wire-symmetric, like the SV7 side.

**Round 429: the from-PCM SV8 encoder is closed and oracle-validated —
and the gapless decode window is re-pinned against the reference
console decoder.** The encoder pipeline is complete: `analysis` (the
32-band polyphase **analysis** filterbank, the forward twin of
`synthesis` — same ISO prototype ÷ 32, forward cosine matrix,
convention pinned by the unity-gain 481-sample round trip through the
oracle-validated synthesis), `sv8_quantize` (the algebraic inverse of
the corpus-pinned absolute law: maximal-SCF selection, ±D-confined
levels, a flat-noise-step `Res` policy), `sv8_frame_build` (per-band
M/S election — mid/side halving, the forward of the pinned undo —
plus the **forced** SCFI-from-equalities rule: the `dscf-1` table has
no identity-delta codeword, and the `Res` cap at the SV8 ring maximum
15), and `sv8_file_encode` (§3 varint/packet writers, `SH` with the
**fixture-pinned CRC-32** — the standard reflected IEEE variant
reproduces all seven corpus checksums; alternates match none —
`RG`/`EI` composers, key-frame-led `AP` packets, `SE`). Registry:
`make_encoder` joins the dual API (`caps.encode`). Measured with the
default settings: stereo multitone ~81/85 dB SNR at ~173 kbps, mono
sine ~82 dB at ~61 kbps, full-band white noise ~65 dB (the filterbank
pair's design-ripple bound); decode → re-encode of our own `AP`
packets is **byte-exact** with exact bit budgets
(`tests/sv8_encoder_pcm.rs`). **Black-box oracle closure**
(`tests/sv8_encoder_oracle.rs`, binary-gated): the reference console
decoder plays our streams to **exactly N input-aligned samples**
(81.3/81.7 dB vs input; 85–86 dB / max 1 LSB parity with our own
decode — the corpus-typical f32-vs-f64 residue), and FFmpeg matches
our window at the `481 + silence` offset (87.7/88.6 dB, max 1 LSB).
Building the encoder surfaced and fixed two decode-side wire bugs:
the §6.5 enumerative index read broke past 16 bits (any M/S bitmap
scope ≥ 20 bands at mid-range counts — unreached by the corpus), and
— the big one — the **gapless window semantics**: the reference
console decoder pins `output = decoded[481 + silence .. 481 +
sample_count]` (a 481-sample synthesis-priming skip the r419
FFmpeg-pinned trim lacked, FFmpeg performing no skip at all), with
the tail past the coded frames supplied first by the reference
producers' **undeclared flush frame** (SV7: after the 11-bit trailer;
SV8: extra coded frames while ≥ 8 real payload bits remain) and then
by zero-fed synthesis drain. Both generations' corpus gates are
re-pinned on the shifted window; the encoder picks the smallest
`beginning_silence` (0..=481) that keeps its real tail inside the
coded frames, so its own streams never rely on drain approximation.

**Round 450: the SV8 seek layer is complete, and the CNS noise
waveform is conformance-proven against the native decoder.** The
newly staged headers-and-coding **§9** closed the last SV8
packet-payload gap, and the crate now speaks the whole of it
(`sv8_seek`): the §9.1 `SO` fixed 5-byte back-patchable
seek-table-offset, the §9.2 `ST` table with its **Golomb `k = 12`
second-difference entry code** (re-composing every parsed corpus
table is **byte-exact** against the reference encoder), and random
access — `Sv8SeekIndex` + `decode_sv8_from_entry` enter the packet
stream at any indexed `AP` and rejoin the linear decode within
±1 LSB past the 481-sample priming transient. The **encoder writes
the layer too** (`SO` back-patch + thinned `ST`), proven end to end
by a third-party demuxer's `-ss` seek landing on an entry-aligned
frame boundary of our own stream and matching its linear decode
byte-for-byte thereafter (`tests/sv8_seek_corpus.rs`,
`tests/sv8_encoder_seek.rs`). On the CNS front, the freshly staged
**native console-decoder oracle** settles the r405 waveform question:
our decode of the `cns-pns` fixtures lands within **±1 LSB per
sample** of the native PCM on both the SV7 stream and its SV8
transcode — the staged two-LFSR generator facts and this crate's
consumption order **are** the native decoder's own (the old
"irreproducible noise" finding was the FFmpeg oracle's different
generator), and our SV7/SV8 decodes of the transcode pair are
identical (`tests/cns_native_oracle.rs`). That identity in turn
unlocks **encoder-side CNS** (opt-in `pns_threshold`): hiss bands go
out as `Res = −1` with an SCF sized to the band's rms — a tones+hiss
encode shrinks −88.7 % at 0.006 % tone-projection error and
noise-loudness ratio 1.000, and the reference console decoder decodes
our CNS streams at max 1 LSB from our own
(`tests/sv8_encoder_cns.rs`). The posture election is now measured
rate-distortion (exact per-band sample-pass wire bits vs measured
L/R-domain error). The round also **fuzz-hardened** the frame
readers: a `fuzz/` libFuzzer harness (3 targets) plus always-on
hostile-input gates surfaced and fixed an SV8 drain DoS (hostile `SH`
totals), an `ST` extrapolation overflow, and an unbounded speculative
allocation (`tests/hostile_inputs.rs`). Finally, the encode side now
covers **both generations from PCM**: `sv7_frame_build` +
`sv7_pcm_encode` land the from-PCM SV7 encoder (§5.1 res-reachability
legality incl. the CNS bridge-band entry, the no-silence-field
gapless geometry with the reference producers' undeclared flush
frame, raw-unsigned escape levels), oracle-closed at **max 1 LSB**
reference-decoder parity — CNS streams included (−85.6 % rate on
tones+hiss) — and 1-LSB FFmpeg parity at the priming offset
(`tests/sv7_encoder_oracle.rs`).

The crate now also grows an **SV7 bitstream encode side** (round 382):
a clean-room-invertible encoder for the SV7 frame body that round-trips
every decode path bit-for-bit against the readers/decoders already in
the crate. Encoding is the exact algebraic inverse of the documented §5
decode — no new format facts. See the `sv7_*_encode` modules below.

Round 385 built the **SV7 `.mpc` file layer** on both sides (round 390
corrected its wire framing against the corpus, above): a §1
fixed-header encoder, a whole-stream composer (`encode_sv7_file` + the
incremental `Sv7FileWriter`), a whole-file decoder (`decode_sv7_file`),
and a unified magic-dispatched entry (`mpc_decode::decode_mpc_stream`)
that routes `MP+` / `MPCK` buffers to the matching whole-stream
decoder. Write → decode round-trips are proven across every §5.4
band-type arm.

## Decode speed

`cargo bench --bench decode_speed` reports how many times faster than
real time the decoders run on one core, for a 30-second stereo test
signal encoded in memory, for every fixture, and for any `.mpc` paths
given after `--`:

```
cargo bench --bench decode_speed -- /path/to/album/*.mpc
```

On an Apple M-series core a 44.1 kHz stereo stream decodes at roughly
900 – 1 300 × real time, in the range of the native console decoder on
the same machine.

## Format outline

Musepack ships in two incompatible stream-format generations:

- **SV7** (a.k.a. MPEGplus / MP+, c. 1997–2005): a 32-band polyphase
  subband filter inherited from MPEG-1 Layer II, with replaced
  bit-allocation, quantisation, and Huffman coding. Files end `.mpc`
  (or legacy `.mp+`).
- **SV8** (c. 2008–): different bitstream packaging (KEY / SIZE /
  PAYLOAD packets, magic `MPCK`) and updated entropy coding, with the
  same subband filter and psychoacoustic model as SV7.

## Module surface

- `framing` — SV7 / SV8 stream-magic identification and the SV8 packet
  outer-frame walker (key + varint size).
- `sh_header` — SV8 `SH` (Stream Header) packet payload field-map
  decoder: CRC, stream version, total / beginning-silence sample
  counts (varint), sample-freq index → Hz, the −1-biased `max_band` and
  `channels` fields, stream M/S, and the block-power → frames-per-`AP`
  derivation (headers-and-coding §2). Surfaced as
  `StreamHeaderPacket::fields()`.
- `sv7_header` — SV7 (`MP+`) fixed-header field-map decoder (the SV7
  analogue of `sh_header`): all 17 fields (frame count, intensity / M/S
  flags, `max_band`, profile, link, sample-freq index, max-level, the
  ReplayGain title/album gain+peak quad, true-gapless + 11-bit
  last-frame samples, fast-seek, reserved, encoder version), the SV7
  32-bit-word byte-swap framing that the field reader runs over
  (headers-and-coding §1 / §4), the `1 ≤ max_band ≤ 31` sanity gate,
  and the stereo-only `channels` + `frame_count × 1152` total-sample
  derivations.
- `packet_stream` / `typed_packet` / `stream_shape` — SV8 packet-stream
  walker, per-kind typed packet views (`SH` / `RG` / `EI` / `SO` /
  `ST` / `AP` / `SE`), and a structural stream observer.
- `rg_header` / `ei_header` — SV8 `RG` (ReplayGain) and `EI` (Encoder
  Info) packet payload field-map decoders
  (`spec/musepack-headers-and-coding.md` §2). `RG` carries the version
  byte plus the title/album gain+peak quad (raw 16-bit, verbatim); `EI`
  carries the packed `profile×8` + PNS flag byte plus the three-byte
  encoder version (major / minor / build), with `profile()` /
  `profile_int()` / `version_word()` helpers. Surfaced as
  `ReplayGainPacket::fields()` and `EncoderInfoPacket::fields()`.
- `huffman` — SV7 entropy tables plus a left-justified-code linear
  decoder and an MSB-first bit reader.
- `sv8_huffman` — the 21 SV8 canonical-Huffman length tables + paired
  symbol maps, with the cumulative-index decoder walk.
- `requant` / `reconstruct` — SV7 requantiser constants and the §2.6
  reconstruction path: PCM-escape centring, the per-`band_type` dequant
  multiply, the relative scalefactor gain ladder, and the **per-granule
  SCF multiply** (each band's 36 samples are 3 granules of 12, each
  granule scaled by its own SCF index — the Layer-II SCFSI inheritance).
  `reconstruct_sv7_band_from_levels` is the integrating entry point that
  joins the §2.5 per-band sample decode to §2.6: it takes the unified
  `[i32; 36]` level buffer from `decode_sv7_band` and, branching on the
  band-type case so each arm's level convention (raw-unsigned PCM-escape
  vs already-centred Huffman vs CNS-PRNG) is centred/dequantised
  correctly, produces the reconstructed `f64` subband samples — relative
  to a caller-supplied SCF anchor (the corpus-pinned **absolute** law
  lives alongside: `reconstruct_sv7_band_absolute` /
  `reconstruct_sv8_band_absolute`), so granule-to-granule and
  anchor-sharing-band loudness is exact.
- `frame_reconstruct` — SV7 §2.6 frame-level reconstruction assembler:
  `reconstruct_frame_channel(bands, anchor)` composes the per-band
  `reconstruct::reconstruct_sv7_band_from_levels` over the Layer-II
  32-subband frame geometry (§1: 32 subbands × 36 samples = 1152 per
  channel), producing the per-channel `SubbandMatrix`
  (`[[f64; 36]; 32]`) — the structure the remaining §2.6 steps (M/S
  undo, then the synthesis filterbank) consume. Uncoded subbands
  reconstruct to silence (the §2.3 / §2.5 "data stored only for
  non-zero bands" convention). Pure composition — no new format facts;
  fail-loud on out-of-range subband / SCF-ladder index / band_type.
- `synthesis` — the §2.6 final step: the **32-band polyphase synthesis
  subband filter** that turns a per-channel reconstructed
  `frame_reconstruct::SubbandMatrix` into PCM. Inherited unchanged from
  MPEG-1 Layer I/II (§1); the algorithm + window table live in the
  in-repo ISO/IEC 11172-3 PDF under `docs/audio/mp3/`, a standards-body
  source the spec (§1, S3) authorises transcribing. `SynthesisFilter`
  carries the persistent 1024-entry `V` FIFO and runs ISO Figure 3-A.2's
  five steps (shift / matrix `N_ik = cos[(16+i)(2k+1)π/64]` / build-`U` /
  window by the 512-tap `D_i` of Table 3-B.3 / sum) per time slot;
  `synthesize_frame_channel` drives it column-by-column over the matrix
  for the 1152 PCM samples of one channel-frame. The matrixing is
  evaluated through a 32-point cosine transform (recursive
  symmetric / antisymmetric halving) and the `V` FIFO is a ring of
  sixteen blocks, so no cosine is taken and nothing is shifted per time
  slot; the literal flow chart is kept as a test reference and the
  production path stays within 1e-9 of an s16 step of it. The 512 `D_i`
  coefficients (`SYNTHESIS_WINDOW`) are transcribed verbatim from the ISO
  Annex B page renders, guarded by a full magnitude-symmetry test over
  all 255 mirror pairs. `MultiChannelSynthesis` owns one persistent
  filter per channel (the filterbank's overlap spans the previous 15
  frames, so each channel's filter must be reused across all frames) and
  `synthesize_stereo_frame_interleaved` produces interleaved `2 × 1152`
  `L, R, …` PCM from the post-M/S-undo L/R subband matrices.
- `smr_alloc` — the perceptual per-band bit-allocation policy shared
  by both encoders (round 454): frame band powers spread into
  neighbours with direction-dependent decay, a quality-scaled
  signal-to-mask margin and absolute floor, and per-band step targets
  from the uniform-quantiser noise law. Drives the `quality` knob
  (0 = coarsest … 10 = finest) of both encoder settings structs and
  the registry's typed options; `None`/unset keeps the flat
  `step_target` allocation. Pure encoder policy — nothing on the wire
  changes beyond the resulting `Res`/SCF choices.
- `analysis` — the 32-band polyphase **analysis** subband filter
  (round 429), the forward counterpart of `synthesis` and the
  encoder's front end: 512-sample FIFO, analysis window = the
  in-crate ISO Table 3-B.3 prototype ÷ 32, forward cosine matrix
  `cos[(2·sb+1)(j−16)π/64]`. Convention pinned empirically against
  the oracle-validated synthesis: unity gain at exactly
  `ANALYSIS_SYNTHESIS_DELAY` (481) samples, ≈ 84 dB round-trip SNR
  (the pair's design ripple); wrong variants collapse to single
  digits.
- `sv8_quantize` / `sv8_frame_build` / `sv8_file_encode` / `sv8_crc`
  — the **from-PCM SV8 encoder** (round 429). `sv8_quantize` inverts
  the corpus-pinned absolute reconstruction law (largest-fitting SCF
  per granule, nearest-level rounding confined to `±D[Res]`, and a
  flat s16-domain noise-step `Res` policy); `sv8_frame_build` elects
  L/R vs M/S per band (mid = `(L+R)/2`, side = `(L−R)/2` — the
  forward of the pinned undo; identical channels elect M/S with a
  silent side, which is also the cheap mono body), caps `Res` at the
  SV8 ring maximum 15, and derives SCFI from the granule-SCF
  equalities (**forced** by the `dscf-1` table's missing
  identity-delta codeword); `sv8_file_encode` composes the stream
  (§3 varint + inclusive-size packet writers, `SH` with the
  fixture-pinned IEEE CRC-32 from `sv8_crc`, `RG`/`EI`,
  key-frame-led `AP` packets, `SE`) with gapless fields chosen so
  the decoder's `481 + silence` window returns exactly the input
  (`encode_sv8_from_pcm_f64` / `_s16`).
- `ms_stereo` — SV7/SV8 §2.6 mid/side stereo-undo:
  `undo_ms_stereo(stereo, ms_flags, undo)` walks a stereo pair of
  `SubbandMatrix` rows, transforming each `msflag`-set subband's
  (mid, side) rows via a caller-supplied `undo(m, s) -> (l, r)` closure
  and passing L/R subbands through. The arithmetic itself is
  corpus-pinned since round 390 (`ms_to_lr`: `L = M + S`,
  `R = M − S`, no normalisation — `undo_ms_stereo_pinned` is the
  knob-free entry); the closure form remains for callers that need to
  override it.
- `scf` — SV7 SCF coding-method decoder (SCFI selector + DSCF deltas).
- `cns` — CNS / noise-substitution two-LFSR PRNG.
- `sv7_band_decode` / `sv7_band_header` — SV7 per-band header loop and
  sample-decode covering every §2.5 case: CNS, empty, grouped (base-3
  q1 triplets / base-5 q2 pairs), per-sample Huffman (Q3..Q7), and the
  linear-PCM escape ladder, all reachable through the unified
  `decode_sv7_band` dispatcher that walks the §2.5 `switch (band_type)`
  ladder end to end (the SV7 sibling of SV8's `decode_sv8_band`). The
  §5.1-grounded `decode_res_header_grounded` reads the per-channel `Res`
  delta chain directly (band-0 raw-4-bit, later-band header-VLC delta
  with the `idx == 4` raw-4-bit escape, stream-gated per-band M/S),
  closing the `RawBandTypeVlc → band_type` remap gap.
- `sv7_scf_decode` — SV7 §5.3 grounded scalefactor decode:
  `decode_sv7_band_scf` reads the SCFI selector then the per-band DSCF
  indices where `SCF[0]` is always coded (delta vs the previous band's
  `SCF[2]`) and `SCF[1]`/`SCF[2]` are coded-off-the-preceding-index or
  copied per the cell-for-cell §5.3 SCFI table, with the `idx == 8`
  raw-6-bit absolute escape and the `index > 1024` clamp flag.
- `sv7_frame_decode` — SV7 single-channel frame-body assembler (the SV7
  counterpart of `sv8_frame_decode`). `decode_sv7_frame_channel` takes a
  channel's §5.1 `Res` sequence and walks each band in the §5 phase
  order — silent empties, CNS PRNG bands (no SCF), and coded bands (§5.3
  SCF threaded off the previous band's `SCF[2]`, the §5.4 1-bit context
  selector for the grouped / per-sample-Huffman cases, then 36 sample
  levels) — emitting a `frame_reconstruct::BandLevels` sequence ready for
  `reconstruct_frame_channel`. (Cross-channel interleaving, the M/S
  undo, and the absolute SCF anchor were closed by the r390 corpus —
  see `sv7_stereo_frame` / `sv7_stream`.)
- `sv8_frame_decode` — SV8 single-channel audio-packet frame-body
  assembler. `decode_sv8_frame_channel` joins the grounded SV8 sub-walks
  in the documented frame-body phase order (§2.3–§2.6): a §6.2
  resolution sweep, then per non-zero band a §6.3 SCFI decode, the §6.3
  per-granule SCF-index reconstruction (threading the previous band's
  `SCF[2]` forward), and the §3.4 sample decode. Empty bands emit a
  silent record; CNS bands fill from the shared PRNG with no SCF layer.
  Output is a per-coded-subband `Sv8BandDecode` sequence (subband index,
  `band_type`, three SCF indices, 36 sample levels) — the structured
  input the §2.6/§3.6 reconstruction (dequant + per-granule SCF multiply
  + synthesis filterbank) consumes. A **synthetic-stream primitive**:
  the r419 corpus pinned real frame bodies as two-channel with three
  band-major passes and temporal SCF memory — `sv8_stereo_frame` is
  the real-stream path.
- `sv8_reconstruct` — SV8 frame-decode → reconstructed subband-sample
  bridge (the SV8 counterpart of `frame_reconstruct`).
  `reconstruct_sv8_frame_channel` turns the `Vec<Sv8BandDecode>` of
  `decode_sv8_frame_channel` into a per-channel `SubbandMatrix` of `f64`
  samples (dequant by the SV7-shared quantiser + the three signed
  per-granule SCF gains relative to a caller anchor);
  `decode_and_reconstruct_sv8_channel` runs decode + reconstruct in one
  call straight from frame-body bits. A dedicated SV8 path because SV8
  levels are already-signed/centred for every arm (no SV7 PCM-escape
  centring) and SV8 SCF indices are signed (`−6..=121`, the §6.3 fold).
- `sv7_stereo_frame` — SV7 §5 **two-channel** frame decode +
  reconstruction. `decode_sv7_stereo_frame` composes the §5.1 shared
  band-type header (both channels + per-band M/S flags), the §5.3/§5.4
  "Left channel is decoded first, then right" per-channel body sweeps,
  and per-channel `reconstruct_frame_channel` into an `Sv7StereoFrame
  { channels: StereoSubbandMatrix, ms_flags }` — exactly the input
  `ms_stereo::undo_ms_stereo` + the synthesis filterbank consume. The
  shared CNS PRNG threads across both channels in decode order; the two
  formerly-GAP §2.6 conventions (absolute SCF anchor, M/S-undo
  arithmetic) stay caller knobs at this layer, pinned by the r390
  corpus at the stream layer (`sv7_stream`).
- `sv7_stream` — SV7 **stereo stream driver**. `Sv7StreamDecoder` owns
  the cross-frame state (one persistent `MultiChannelSynthesis` — the
  filterbank overlap spans 15 frames — a shared CNS PRNG, and the §2.6
  M/S-undo closure); `decode_frame` runs the full §2.6 per-frame pipeline
  (stereo decode + reconstruct → M/S undo → synthesis, interleaved L,R,…)
  over a caller-positioned `Sv7BitReader`; `decode_frames` loops it across
  the non-byte-aligned (§2.2) continuous bit run; `decode_body_bytes`
  takes a **raw** (non-swapped) body buffer and applies the §4
  `sv7_word_swap` internally so the caller need not hand-swap; and
  `from_header` constructs the driver straight from a parsed
  `sv7_header::Sv7HeaderFields` (`max_band` + M/S flag). The driver
  itself stays positioning-agnostic (body bytes or a positioned
  reader); the whole-file positioning (§1.1: the body run begins at
  bit 200 of the word-swapped stream) is owned by `sv7_file_decode`
  (round 385).
- `sv7_word_swap` — the §4 SV7 **32-bit-word body byte-swap**.
  `word_swap_sv7_body(raw)` turns a raw SV7 body buffer (the continuous
  bit run after the §1 fixed header) into the byte order the
  `huffman::Sv7BitReader` walks: each aligned 4-byte group is reversed
  (a little-endian 32-bit word re-serialised big-endian, so the
  MSB-first reader visits the word's bits high-to-low), the historic
  "read in 32-LSB units" packing. A partial trailing group zero-extends
  to a full word before reversal so every real body byte lands at its
  word-swapped position; `word_swap_sv7_body_in_place` is the
  allocation-free variant for already-word-aligned buffers. SV8 needs no
  analogue (§4: SV8 loads bytes in natural order). This is the transform
  that lets `sv7_stream::Sv7StreamDecoder::decode_body_bytes` take a raw
  body rather than a pre-swapped, hand-positioned reader. The SV7 header
  parser (`sv7_header`) shares this one definition (its private swap is
  now a test-only alias), so header and body word-swap are no longer
  duplicated.
- `sv7_bitwriter` / `sv7_huffman_encode` / `sv7_band_header_encode` /
  `sv7_scf_encode` / `sv7_sample_encode` / `sv7_frame_encode` /
  `sv7_stereo_frame_encode` — the **SV7 encode side** (round 382): the
  exact inverse of the SV7 decode path, each module round-tripped
  bit-for-bit against its decode counterpart. `Sv7BitWriter` is the
  MSB-first inverse of `huffman::Sv7BitReader`; `write_symbol` inverts
  `huffman::decode` (symbol → `mpc_huffman` codeword — valid because each
  staged table is a canonical prefix code); `encode_res_header_grounded`
  inverts the §5.1 `Res` header (band-0 raw + delta-or-escape later
  bands + gated M/S bit); `encode_sv7_band_scf` / `choose_scfi` invert
  the §5.2/§5.3 SCFI+DSCF layer (with sharing-maximal SCFI selection);
  `encode_sv7_band` inverts the §2.5 sample switch (base-3/base-5 grouped
  packs, per-sample Huffman, linear-PCM escape; CNS/empty emit no bits);
  `encode_sv7_frame_channel` composes the single-channel §5 body
  (SCF → context-selector → samples per coded band); and
  `encode_sv7_stereo_frame` composes the two-channel body (shared §5.1
  header + left-then-right bodies, CNS PRNG threading intact). The
  escape-vs-delta and SCFI *choices* are encoder policy; no new format
  facts. The full `.mpc` writer above these bodies landed in round 385
  (`sv7_header_encode` / `sv7_file_encode`).
- `sv7_header_encode` / `sv7_file_encode` / `sv7_file_decode` /
  `mpc_decode` — the **SV7 whole-file layer** (round 385).
  `sv7_header_encode` is the exact inverse of `sv7_header::parse`
  (the logical 200-bit header run, or the standalone 28-byte on-disk
  header; fail-loud per-field width validation via
  `Error::HeaderFieldOutOfRange`). `encode_sv7_file` composes header
  + the §1.1 continuous audio bit run (frame bodies back-to-back from
  bit 200, no per-frame length prefix) + the single §4 word-swap;
  `Sv7FileWriter` is the incremental push-frame builder
  (byte-identical output, auto `frame_count`, `finish_gapless` for §1
  fields 13/14). `decode_sv7_file` walks the whole file back to
  interleaved PCM (exactly `frame_count` frames, fail-loud on
  truncation, gapless trim via
  `Sv7HeaderFields::effective_total_samples`); and
  `decode_mpc_stream` dispatches a raw buffer by magic to the SV7 or
  SV8 whole-stream decoder — `decode_mpc_stream_tagged` (round 454)
  additionally passes over a leading ID3v2 block (bounded magic
  resync; trailing APEv2/ID3 tails already sit outside both
  generations' in-stream terminators). Spec-grounded (§1/§1.1/§4) and
  corpus-validated against externally-encoded files since round 390
  (`tests/sv7_corpus.rs`).
- `sv8_stereo_frame` — the SV8 **two-channel frame-body decode**
  (round 419, fixture-pinned): `Max_used_Band` (keyframe log code over
  the count range / non-key `Bands` delta), the §6.2 stereo resolution
  walk (top-down, L/R interleaved per band, per-channel delta+context
  chains), the §6.2 M/S bitmap over non-zero bands (mask MSB = lowest
  band), then three band-major passes ascending: SCFI (joint packed;
  CNS bands participate), DSCF (temporal per-band per-channel `SCF[2]`
  memory via `Sv8FrameState`; absolute raw-7-bit base on key frame or
  first use), and samples (L then R). `reconstruct_sv8_stereo_frame`
  applies the SV7-shared absolute law per band/channel. Real frame
  bodies are always two-channel — a mono `SH` merely selects mono
  output.
- `sv8_huffman_encode` / `sv8_stereo_frame_encode` — the **SV8 encode
  side** (round 419): canonical-Huffman symbol→codeword inversion for
  all 21 staged tables plus §6.5 log/enumerative encoders
  (exhaustively round-tripped), and the frame-body encoder inverting
  `decode_sv8_stereo_frame` phase-for-phase (shared `Sv8FrameState`
  temporal SCF memory; DSCF escape forms forced by the delta value).
  Corpus-proven wire symmetry: every fixture `AP` payload re-encodes
  byte-identically (`tests/sv8_corpus_reencode.rs`).
- `sv8_stream` — SV8 **stream drivers**. `Sv8StreamDecoder` (round
  419) is the real-stream driver: whole `AP` packets in the
  fixture-pinned two-channel layout, persistent two-channel synthesis
  + free-running CNS PRNG + per-packet-reset SCF memory, M/S undo,
  absolute loudness, interleaved or mono output.
  `Sv8MonoStreamDecoder` remains as the single-channel-body primitive
  for synthetic frame runs (per-frame
  `Sv8FrameParams { nbands, new_block }` caller-supplied).
- `sv8_decode` — SV8 **whole-stream decode** (round 419).
  `decode_sv8_stream` walks an `MPCK` buffer (`SH` → `AP`×N → `SE`),
  drives the `Sv8StreamDecoder` with
  `min(frames_per_audio_packet, frames remaining)` frames per packet
  (frame totals from the `SH` sample count), and gapless-trims the
  output to the `SH` totals, emitting `Sv8DecodedStream { header,
  audio_packets, frames_decoded, pcm }` + a `pcm_s16` helper. Mono and
  stereo; >2 channels rejected (`ChannelCountInvalid`).
- `sv8_band_decode` / `sv8_band_header` / `sv8_sample_decode` /
  `sv8_context` / `sv8_scf_header` / `sv8_dscf_loop` — SV8
  band-resolution walk, per-band sample-decode dispatcher (CNS / empty
  / **sparse** / grouped / context-Huffman / large-coefficient escape
  arms), and scalefactor layer. The sparse arm (§6.4.1) decodes each
  band as two halves of 18: a `sv8-canonical-q1` non-zero count per
  half, a §6.5 enumerative (combinatorial) position-selection codeword
  (binomial-coded, computed — no new tables), and one sign bit per
  present `±1` sample. Every SV8 §3.4 sample-decode arm is now wired.
  The §6.3 scalefactor layer is now **grounded** too:
  `sv8_scf_header::decode_sv8_scfi` picks the SCFI context by non-zero
  channel count and splits the packed value into L/R selectors
  (`left = value >> (2·cnt)`, `right = value & 3`), and
  `sv8_dscf_loop::decode_sv8_band_scf` reconstructs the three per-granule
  SCF indices — `SCF[0]` new-block raw7−6 or `dscf-2` delta (escape 64),
  `SCF[1]`/`SCF[2]` shared-or-`dscf-1`-delta (escape 31) — each folded
  `((prev−25+delta) & 127) − 6`. The legacy GAP-knob raw walks are
  retained.
- `sv8_band_header` — the §6.2 band-resolution outer walk is now
  **grounded** (was GAP-knobs). `decode_band_resolutions_grounded`
  decodes bands top-down: the top band reads res-1 (context 0), each
  lower band picks its context from "band-above `Res` > 2" (res-2 vs
  res-1) and folds `Res[n] = canon(Res, ctx) + Res[n+1]`, with the
  §6.2 signed wrap "values above 15 wrap by −17" (raw `16 → −1` CNS)
  applied to both the top value and every delta sum — closing the
  `RawResVlc → band_type` remap GAP and emitting signed `i8`
  band_types (ascending order) ready for `sv8_band_type_case`. The
  §6.2 `Max_used_Band` count is wired for both packet kinds:
  `decode_keyframe_max_used_band` (a §6.5 bounded "log" /
  truncated-binary code over `0..max_band+1`) and
  `decode_nonkey_max_used_band` (`last_max_band + canon(Bands)`, with
  the ">32 wraps by −33" fold). `decode_log_code` is the reusable §6.5
  bounded-log primitive (also serving M/S `cnt`). The §6.2 SV8 mid/side
  band-selection bitmap is wired too: `decode_sv8_ms_flags(reader, tot)`
  reads `cnt` (M/S band count) via the log code, then a §6.5
  enumerative codeword naming `min(cnt, tot−cnt)` of the `tot`
  non-zero-channel bands (complement-inverted when `cnt > tot/2`),
  returning a top-down `Vec<bool>` for the `ms_stereo` undo step.
- `sv8_context` — the SV8 §6.4.2 first-order context model, now
  grounded. `Sv8Context` is the running accumulator the context-adaptive
  sample arms use to pick their canonical-Huffman table half: per `Res`
  it inits `idx = 2 × thres[Res]` (thresholds `Res 2→3, 5→1, 6→3, 7→4,
  8→8`), selects context-1 when `idx > thres` else context-0, and folds
  `idx = (idx >> 1) + |q|` per sample (cases 5..=8) or
  `idx = (idx >> 1) + var[tmp]` per group (case 2), where `var[tmp]` is
  the summed magnitude of the three base-5 samples the product index
  `tmp` encodes (computed from §6.4.2/§5.5, no new table). This closes
  the two context-selection GAP-knobs `sv8_sample_decode` previously
  carried; `decode_sv8_context_band_grounded` /
  `decode_sv8_grouped3_band_grounded` / `decode_sv8_band_grounded` are
  the knob-free canonical decode paths (the closure-knob variants are
  retained for callers that need to override the predicate).

## Formerly tracked gaps — closure ledger (all closed)

- **SV7 absolute SCF anchor — CLOSED (round 390, corpus-pinned):**
  `reconstruct::sv7_absolute_scf_gain` (unity at index 1, s16 domain).
  The **SV8** absolute anchor is **CLOSED too (round 419)**: the
  lossless-transcode corpus pins it as the same law
  (`reconstruct::reconstruct_sv8_band_absolute`).
- **SV7 M/S undo arithmetic — CLOSED (round 390, corpus-pinned):**
  `ms_stereo::ms_to_lr` (`L = M + S`, `R = M − S`) — corpus-proven for
  the SV8 path too (round 419); the generic closure entry point
  remains.
- **CNS scalefactor participation — CLOSED (round 405, wire-pinned;
  round 450, waveform-pinned):** the `cns-pns` fixtures prove CNS
  bands take part in SCFI + DSCF while reading zero sample bits, and
  the native-oracle gates prove the decoded noise waveform itself to
  ±1 LSB (`tests/cns_native_oracle.rs`).
- **`SO` / `ST` seek payloads — CLOSED (round 450):** the §9 field
  maps are wired both ways in `sv8_seek` (parse + compose, corpus
  byte-exact), with random access and encoder-side generation. No
  SV8 packet-payload gap remains.
- **32-band polyphase synthesis filterbank** — **WIRED** (round 366,
  `synthesis`). The reconstruction path now runs end-to-end to PCM for
  both generations: per-band decode → dequant + per-granule-SCF multiply
  → per-channel `frame_reconstruct::SubbandMatrix` (SV7 via
  `reconstruct_frame_channel`, SV8 via
  `sv8_reconstruct::reconstruct_sv8_frame_channel`) →
  `synthesis::synthesize_frame_channel` → 1152 PCM samples. The
  synthesis window `D_i` (ISO Table 3-B.3) and the `N_ik` matrixing
  formula were transcribed from the in-repo ISO 11172-3 PDF under
  `docs/audio/mp3/` — the spec (§1, source S3) authorises transcribing
  that repo-resident standards document, so this was never a docs-gap.
  Output is still **relative** loudness (the absolute SCF anchor below).
- **Stream-level decode loop** — **WIRED** (round 371). The full pipeline
  (header → per-frame decode/recon → M/S undo → filterbank → interleaved
  / mono output) now runs end-to-end for the grounded subset: SV7 stereo
  via `sv7_stream::Sv7StreamDecoder`, and SV8 mono keyframe streams via
  `sv8_decode::decode_sv8_mono_stream` → `sv8_stream::Sv8MonoStreamDecoder`,
  with the filterbank overlap + CNS PRNG threaded across frames. The
  SV8 **stereo / multi-frame-`AP`** path is **closed too (round 419)**:
  `sv8_decode::decode_sv8_stream` drives `sv8_stream::Sv8StreamDecoder`
  over the fixture-pinned two-channel frame layout
  (`sv8_stereo_frame`), chaining key → non-key frames inside each
  packet and resetting the SCF memory at packet boundaries, with
  gapless trim to the `SH` totals. The SV7 **whole-file
  path is closed and externally validated** (rounds 385 + 390): a raw
  `.mpc` buffer decodes end-to-end to s16-domain PCM over the
  corpus-pinned framing (20-bit per-frame prefixes, 11-bit trailer),
  `sv7_file_encode` writes the same layout (round-trip proven), and
  the four-fixture corpus gates hold every decoded sample within
  ±1 LSB of the FFmpeg oracle; the seven-fixture SV8 corpus gates do
  the same for SV8 (`tests/sv8_corpus.rs`).

The SV8 sparse band (case 1) is now wired (see `sv8_sample_decode`),
and the SV8 packet-size varint convention is resolved as inclusive
(`spec/musepack-headers-and-coding.md` §3).

## Codec category

This crate owns the **Musepack bitstream** only — SV7 frame layout and
SV8 packet structure (SV8's packet framing is intrinsic to the format).
Metadata tags wrapped around a stream are **passed over, not parsed**:
the whole-stream decoders skip a leading ID3v2 block and ignore
trailing APEv2/ID3 tails (headers-and-coding §9.2/§9.3), while tag
*content* parsing (ReplayGain from APEv2, etc.) routes through the
relevant sibling crate.

## License

MIT — see `LICENSE`.
