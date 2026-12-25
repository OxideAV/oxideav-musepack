//! Decode-speed timing harness: reports how many times faster than
//! real time the SV7 and SV8 decoders run on one core.
//!
//! Run with `cargo bench --bench decode_speed`. With no arguments it
//! decodes two streams built in memory by the crate's own encoders from
//! a deterministic 30-second stereo test signal (tones, a sweep and
//! broadband noise, so every subband carries data) plus every fixture
//! under `tests/fixtures/`. Any `.mpc` paths passed after `--` are
//! timed as well:
//!
//! ```text
//! cargo bench --bench decode_speed -- /path/to/a.mpc /path/to/b.mpc
//! ```
//!
//! Each stream is decoded several times; the best wall-clock time is
//! reported (the decoder is single-threaded, so that is one core).
//!
//! Cargo passes `--bench` when it runs this target as a benchmark. When
//! the target is run any other way (for example by
//! `cargo test --all-targets`) it only decodes a one-second signal once
//! as a smoke test.

use std::time::{Duration, Instant};

use oxideav_musepack::mpc_decode::decode_mpc_stream;
use oxideav_musepack::sv7_pcm_encode::{Sv7EncoderSettings, encode_sv7_from_pcm_f64};
use oxideav_musepack::sv8_file_encode::{Sv8EncoderSettings, encode_sv8_from_pcm_f64};

const SAMPLE_RATE: f64 = 44_100.0;

/// A deterministic stereo test signal: three tones with slow amplitude
/// movement, a logarithmic sweep and uniform noise from a linear
/// congruential generator.
fn test_signal(seconds: usize) -> Vec<f64> {
    let n = seconds * SAMPLE_RATE as usize;
    let mut pcm = Vec::with_capacity(n * 2);
    let mut lcg: u32 = 0x1234_5678;
    let tau = core::f64::consts::TAU;
    for t in 0..n {
        let x = t as f64 / SAMPLE_RATE;
        lcg = lcg.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let noise_l = f64::from((lcg >> 16) as i16) / 32768.0;
        lcg = lcg.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let noise_r = f64::from((lcg >> 16) as i16) / 32768.0;
        let envelope = 0.6 + 0.4 * (tau * 0.37 * x).sin();
        let sweep_hz = 80.0 * (2.0_f64).powf((x * 0.9) % 7.5);
        let tones = 5000.0 * (tau * 220.0 * x).sin()
            + 3000.0 * (tau * 1760.0 * x).sin()
            + 1500.0 * (tau * 7040.0 * x).sin();
        let sweep = 4000.0 * (tau * sweep_hz * x).sin();
        pcm.push(envelope * (tones + sweep) + 1200.0 * noise_l);
        pcm.push(envelope * (tones * 0.8 - sweep) + 1200.0 * noise_r);
    }
    pcm
}

/// Decode `bytes` `rounds` times; print and return the best ratio of
/// audio duration to decode time.
fn time_decode(label: &str, bytes: &[u8], rounds: usize) -> f64 {
    let mut best = Duration::MAX;
    let mut audio_seconds = 0.0;
    for _ in 0..rounds {
        let start = Instant::now();
        let decoded = decode_mpc_stream(bytes).expect("stream decodes");
        let elapsed = start.elapsed();
        best = best.min(elapsed);
        let frames = decoded.pcm().len() / usize::from(decoded.channels());
        let rate = f64::from(decoded.sample_rate_hz().unwrap_or(44_100));
        audio_seconds = frames as f64 / rate;
        std::hint::black_box(decoded);
    }
    let ratio = audio_seconds / best.as_secs_f64();
    println!(
        "{label:<44} {audio_seconds:8.2} s audio  {:9.3} ms  {ratio:8.1} x real time",
        best.as_secs_f64() * 1e3,
    );
    ratio
}

fn fixture_streams() -> Vec<(String, Vec<u8>)> {
    let mut out = Vec::new();
    for family in ["sv7", "sv8"] {
        let dir = format!("{}/tests/fixtures/{family}", env!("CARGO_MANIFEST_DIR"));
        let Ok(entries) = std::fs::read_dir(&dir) else {
            continue;
        };
        let mut names: Vec<_> = entries
            .flatten()
            .filter(|e| e.path().is_dir())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        names.sort();
        for name in names {
            if let Ok(bytes) = std::fs::read(format!("{dir}/{name}/input.mpc")) {
                out.push((format!("fixture {family}/{name}"), bytes));
            }
        }
    }
    out
}

fn main() {
    let benchmarking = std::env::args().any(|a| a == "--bench");
    let paths: Vec<String> = std::env::args()
        .skip(1)
        .filter(|a| !a.starts_with("--"))
        .collect();

    let seconds = if benchmarking { 30 } else { 1 };
    let rounds = if benchmarking { 5 } else { 1 };
    let pcm = test_signal(seconds);
    let sv7 = encode_sv7_from_pcm_f64(
        &pcm,
        2,
        0,
        &Sv7EncoderSettings::default().with_quality(Some(5.0)),
    )
    .expect("SV7 encode");
    let sv8 = encode_sv8_from_pcm_f64(
        &pcm,
        2,
        0,
        &Sv8EncoderSettings::default().with_quality(Some(5.0)),
    )
    .expect("SV8 encode");
    let kbps = |len: usize| len as f64 * 8.0 / seconds as f64 / 1000.0;
    println!(
        "test signal: {seconds} s stereo 44.1 kHz; SV7 {:.0} kbit/s, SV8 {:.0} kbit/s",
        kbps(sv7.bytes.len()),
        kbps(sv8.bytes.len()),
    );

    time_decode("SV7 test signal", &sv7.bytes, rounds);
    time_decode("SV8 test signal", &sv8.bytes, rounds);
    if !benchmarking {
        return;
    }
    for (label, bytes) in fixture_streams() {
        time_decode(&label, &bytes, 20);
    }
    for path in paths {
        match std::fs::read(&path) {
            Ok(bytes) => {
                time_decode(&path, &bytes, 3);
            }
            Err(e) => eprintln!("{path}: {e}"),
        }
    }
}
