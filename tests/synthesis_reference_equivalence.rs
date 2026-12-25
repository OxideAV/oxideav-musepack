//! The synthesis filterbank's fast matrixing must not change the
//! decoder's output.
//!
//! Every fixture stream (SV7 and SV8) is decoded twice: once with the
//! production filterbank, which matrixes through a 32-point cosine
//! transform, and once with the direct form of ISO/IEC 11172-3
//! Figure A.2, which evaluates a cosine for each of the 2048 matrixing
//! products of a time slot. The two are the same mathematics with
//! different rounding, so the gate is: the `f64` PCM agrees to within
//! 1e-7 of one s16 step, and the rounded s16 PCM is identical. The same
//! holds for three longer streams built by the crate's own encoders.

use oxideav_musepack::mpc_decode::decode_mpc_stream;
use oxideav_musepack::sv7_pcm_encode::{Sv7EncoderSettings, encode_sv7_from_pcm_f64};
use oxideav_musepack::sv8_file_encode::{Sv8EncoderSettings, encode_sv8_from_pcm_f64};
use oxideav_musepack::synthesis::set_direct_form_reference;

fn fixture_streams() -> Vec<(String, Vec<u8>)> {
    let mut out = Vec::new();
    for family in ["sv7", "sv8"] {
        let dir = format!("{}/tests/fixtures/{family}", env!("CARGO_MANIFEST_DIR"));
        let mut names: Vec<_> = std::fs::read_dir(&dir)
            .unwrap_or_else(|e| panic!("read {dir}: {e}"))
            .flatten()
            .filter(|e| e.path().is_dir())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        names.sort();
        for name in names {
            let path = format!("{dir}/{name}/input.mpc");
            let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("read {path}: {e}"));
            out.push((format!("{family}/{name}"), bytes));
        }
    }
    out
}

fn decode_pcm(bytes: &[u8], direct_form: bool) -> Vec<f64> {
    set_direct_form_reference(direct_form);
    let decoded = decode_mpc_stream(bytes);
    set_direct_form_reference(false);
    decoded.expect("stream decodes").pcm().to_vec()
}

/// Largest deviation from the direct form allowed, in s16 steps.
const MAX_DEVIATION: f64 = 1e-7;

fn assert_same(label: &str, bytes: &[u8]) {
    let production = decode_pcm(bytes, false);
    let reference = decode_pcm(bytes, true);
    assert!(!production.is_empty(), "{label}: no PCM decoded");
    assert_eq!(
        production.len(),
        reference.len(),
        "{label}: PCM length differs"
    );
    for (at, (&a, &b)) in production.iter().zip(&reference).enumerate() {
        assert!(
            (a - b).abs() <= MAX_DEVIATION,
            "{label}: sample {at}: {a} vs direct form {b}"
        );
        assert_eq!(
            a.round(),
            b.round(),
            "{label}: sample {at} rounds differently: {a} vs direct form {b}"
        );
    }
}

#[test]
fn every_fixture_decodes_like_the_direct_form() {
    let streams = fixture_streams();
    // 5 SV7 + 8 SV8 streams; a missing directory must not pass silently.
    assert_eq!(streams.len(), 13, "fixture corpus changed size");
    for (label, bytes) in &streams {
        assert_same(label, bytes);
    }
}

/// Three seconds of tones plus broadband noise, so all 32 subbands and
/// every quantiser class carry data.
fn busy_stereo_signal() -> Vec<f64> {
    let n = 3 * 44_100;
    let tau = core::f64::consts::TAU;
    let mut lcg: u32 = 0x0BAD_5EED;
    let mut pcm = Vec::with_capacity(n * 2);
    for t in 0..n {
        let x = t as f64 / 44_100.0;
        lcg = lcg.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        let noise = f64::from((lcg >> 16) as i16);
        let tones = 9000.0 * (tau * 330.0 * x).sin() + 4000.0 * (tau * 5200.0 * x).sin();
        pcm.push(tones + 0.2 * noise);
        pcm.push(0.7 * tones - 0.25 * noise);
    }
    pcm
}

#[test]
fn encoded_busy_streams_decode_like_the_direct_form() {
    let pcm = busy_stereo_signal();
    let sv7 = encode_sv7_from_pcm_f64(&pcm, 2, 0, &Sv7EncoderSettings::default()).unwrap();
    assert_same("encoded SV7", &sv7.bytes);
    let sv8 = encode_sv8_from_pcm_f64(&pcm, 2, 0, &Sv8EncoderSettings::default()).unwrap();
    assert_same("encoded SV8", &sv8.bytes);
    let mono: Vec<f64> = pcm.iter().step_by(2).copied().collect();
    let sv8_mono = encode_sv8_from_pcm_f64(&mono, 1, 0, &Sv8EncoderSettings::default()).unwrap();
    assert_same("encoded SV8 mono", &sv8_mono.bytes);
}
