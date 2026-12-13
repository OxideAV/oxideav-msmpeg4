//! Run with `cargo test --test docs_corpus -- --ignored` after staging
//! the separate `docs/video/msmpeg4-fixtures` corpus. Missing inputs fail the run.
//!
//! Integration tests against the docs/video/msmpeg4-fixtures/ corpus.
//!
//! Each fixture under `../../docs/video/msmpeg4-fixtures/<name>/` carries
//! an `input.avi` (FFmpeg-encoded MSMPEG4 v3 stream) and an
//! `expected.yuv` (FFmpeg-decoded ground truth). This driver decodes
//! every fixture through the in-tree [`MsMpeg4Decoder`] (via the
//! registry) and reports per-fixture pixel-match + per-plane PSNR vs
//! the reference YUV.
//!
//! The tiny I-frame and six FOURCC variants must match byte for byte.
//! The remaining clips have per-plane PSNR regression thresholds in dB,
//! set a few dB below the observed aggregate results. These fixtures
//! measure agreement with a specific reference decode. They cannot
//! independently establish conformance to the Microsoft specification.
//!
//! # Workspace policy
//!
//! Per the docs/video/msmpeg4-fixtures/README.md "clean-room boundary"
//! warning, the *cleanroom docs workspace* (`docs/video/msmpeg4/`) must
//! NOT consume this corpus. We are the **implementer crate**, NOT the
//! cleanroom workspace, so consumption here is explicitly blessed.
//! The corpus files are consumed as opaque black-box reference data.

use std::fs;
use std::path::PathBuf;

use oxideav_core::{
    CodecId, CodecParameters, CodecRegistry, CodecResolver, CodecTag, Decoder, Frame, Packet,
    ProbeContext, time::TimeBase,
};

/// Locate `docs/video/msmpeg4-fixtures/<name>/`. Tests run with CWD set
/// to the crate root, so we walk two levels up to reach the workspace
/// root and then into `docs/`.
fn fixture_dir(name: &str) -> PathBuf {
    PathBuf::from("../../docs/video/msmpeg4-fixtures").join(name)
}

/// Extract every `00dc` (video) payload from an AVI file in stream
/// order. Mirror of the helper in `tests/reference_roundtrip.rs`.
fn all_video_chunks(avi: &[u8]) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let mut i = 12;
    while i + 8 <= avi.len() {
        let fourcc = &avi[i..i + 4];
        let size = u32::from_le_bytes([avi[i + 4], avi[i + 5], avi[i + 6], avi[i + 7]]) as usize;
        if fourcc == b"00dc" && size > 0 {
            let payload_start = i + 8;
            let payload_end = payload_start + size;
            if payload_end <= avi.len() {
                out.push(avi[payload_start..payload_end].to_vec());
            }
            let mut next = payload_end;
            if !next.is_multiple_of(2) {
                next += 1;
            }
            i = next;
        } else if fourcc == b"RIFF" || fourcc == b"LIST" {
            i += 12;
        } else {
            let mut next = i + 8 + size;
            if !next.is_multiple_of(2) {
                next += 1;
            }
            i = next;
        }
    }
    out
}

/// Extract the FourCC from an AVI's `strh` chunk (the BITMAPINFOHEADER's
/// `biCompression` field at offset 0xC0 in the standard FFmpeg-emitted
/// AVI). Falls back to `*b"DIV3"` if not found — the README confirms
/// that all six fourcc-* fixtures share the same elementary bitstream.
fn fourcc_from_avi(avi: &[u8]) -> [u8; 4] {
    // FFmpeg's standard AVI layout puts the BITMAPINFOHEADER fourcc at
    // offset 0xC0 (= 192). A robust parser would walk the strf chunk;
    // for our deterministic FFmpeg-generated corpus a fixed offset
    // suffices.
    if avi.len() >= 0xC4 {
        let fc = [avi[0xC0], avi[0xC1], avi[0xC2], avi[0xC3]];
        // Sanity: must look like ASCII letters / digits.
        if fc.iter().all(|b| b.is_ascii_graphic()) {
            return fc;
        }
    }
    *b"DIV3"
}

/// Per-frame plane-by-plane diff result.
#[derive(Default, Clone, Copy)]
struct PlaneDiff {
    total_pixels: usize,
    exact_pixels: usize,
    sum_sq_err: u64,
    max_abs_diff: u32,
}

impl PlaneDiff {
    fn merge(&mut self, other: &PlaneDiff) {
        self.total_pixels += other.total_pixels;
        self.exact_pixels += other.exact_pixels;
        self.sum_sq_err += other.sum_sq_err;
        self.max_abs_diff = self.max_abs_diff.max(other.max_abs_diff);
    }

    fn psnr_db(&self) -> f64 {
        if self.total_pixels == 0 || self.sum_sq_err == 0 {
            return f64::INFINITY;
        }
        let mse = self.sum_sq_err as f64 / self.total_pixels as f64;
        // PSNR for 8-bit unsigned: 10*log10(255^2 / MSE).
        10.0 * (255.0_f64 * 255.0_f64 / mse).log10()
    }

    fn match_pct(&self) -> f64 {
        if self.total_pixels == 0 {
            0.0
        } else {
            self.exact_pixels as f64 / self.total_pixels as f64 * 100.0
        }
    }
}

fn diff_plane(ours: &[u8], reference: &[u8]) -> PlaneDiff {
    let mut d = PlaneDiff::default();
    assert_eq!(ours.len(), reference.len(), "plane size");
    let n = ours.len();
    d.total_pixels = n;
    for i in 0..n {
        let a = ours[i] as i32;
        let b = reference[i] as i32;
        let delta = (a - b).unsigned_abs();
        if delta == 0 {
            d.exact_pixels += 1;
        }
        if delta > d.max_abs_diff {
            d.max_abs_diff = delta;
        }
        d.sum_sq_err += (delta as u64) * (delta as u64);
    }
    d
}

#[derive(Clone, Copy, Debug)]
enum Tier {
    /// Must decode bit-exactly. Test fails on any divergence.
    BitExact,
    MinPsnr {
        y: f64,
        uv: f64,
    },
}

struct CorpusCase {
    name: &'static str,
    width: usize,
    height: usize,
    n_frames: usize,
    tier: Tier,
}

type FrameDiff = (PlaneDiff, PlaneDiff, PlaneDiff);

fn decode_fixture(case: &CorpusCase) -> Vec<FrameDiff> {
    let dir = fixture_dir(case.name);
    let avi_path = dir.join("input.avi");
    let yuv_path = dir.join("expected.yuv");
    let avi = fs::read(&avi_path).unwrap_or_else(|e| panic!("{}: {e}", avi_path.display()));
    let yuv_ref = fs::read(&yuv_path).unwrap_or_else(|e| panic!("{}: {e}", yuv_path.display()));
    let chunks = all_video_chunks(&avi);
    assert_eq!(
        chunks.len(),
        case.n_frames,
        "{}: AVI frame count",
        case.name
    );

    let fourcc = fourcc_from_avi(&avi);
    let cls = oxideav_msmpeg4::classify(&chunks[0], Some(&fourcc));
    let cid_str = cls.codec_id().expect("unknown fixture codec");

    // Build a registry, register our decoders, resolve via tag, and
    // construct an actual decoder instance.
    let mut reg = CodecRegistry::new();
    oxideav_msmpeg4::register_codecs(&mut reg);

    // Sanity-check that the registry resolves this fourcc to the same
    // codec id classify() picked (catches a registry/router mismatch).
    let tag = CodecTag::fourcc(&fourcc);
    let ctx = ProbeContext::new(&tag).packet(&chunks[0]);
    let resolved = CodecResolver::resolve_tag(&reg, &ctx);
    assert_eq!(
        resolved.as_ref().map(|c| c.as_str()),
        Some(cid_str),
        "{}: registry and classify disagree",
        case.name
    );

    let mut params = CodecParameters::video(CodecId::new(cid_str));
    params.width = Some(case.width as u32);
    params.height = Some(case.height as u32);
    let mut dec: Box<dyn Decoder> = reg.first_decoder(&params).expect("make_decoder");

    let y_size = case.width * case.height;
    let cw = case.width / 2;
    let ch = case.height / 2;
    let uv_size = cw * ch;
    let frame_size = y_size + 2 * uv_size;

    let expected_total = case.n_frames * frame_size;
    assert_eq!(
        yuv_ref.len(),
        expected_total,
        "{}: expected.yuv size",
        case.name
    );
    let mut outcomes = Vec::with_capacity(case.n_frames);

    for (pkt_idx, frame_bytes) in chunks.iter().enumerate() {
        let mut pkt = Packet::new(0, TimeBase::new(1, 1000), frame_bytes.clone());
        pkt.pts = Some(pkt_idx as i64);
        dec.send_packet(&pkt)
            .unwrap_or_else(|e| panic!("packet {pkt_idx}: {e}"));
        loop {
            match dec.receive_frame() {
                Ok(Frame::Video(vf)) => {
                    let visible_idx = outcomes.len();
                    assert!(visible_idx < case.n_frames, "extra frame {visible_idx}");
                    let off = visible_idx * frame_size;
                    let ref_y = &yuv_ref[off..off + y_size];
                    let ref_u = &yuv_ref[off + y_size..off + y_size + uv_size];
                    let ref_v = &yuv_ref[off + y_size + uv_size..off + frame_size];
                    assert_eq!(vf.planes.len(), 3, "frame {visible_idx}: plane count");
                    let dy = diff_plane(&vf.planes[0].data, ref_y);
                    let du = diff_plane(&vf.planes[1].data, ref_u);
                    let dv = diff_plane(&vf.planes[2].data, ref_v);
                    outcomes.push((dy, du, dv));
                }
                Ok(_) => panic!("{}: expected video", case.name),
                Err(oxideav_core::Error::NeedMore) => break,
                Err(e) => panic!("packet {pkt_idx}: receive_frame: {e}"),
            }
        }
    }

    assert_eq!(
        outcomes.len(),
        case.n_frames,
        "{}: decoded frame count",
        case.name
    );
    outcomes
}

fn evaluate(case: &CorpusCase) {
    let outcomes = decode_fixture(case);

    let mut agg_y = PlaneDiff::default();
    let mut agg_u = PlaneDiff::default();
    let mut agg_v = PlaneDiff::default();
    for (i, (dy, du, dv)) in outcomes.iter().enumerate() {
        let psnr_y = dy.psnr_db();
        let psnr_u = du.psnr_db();
        let psnr_v = dv.psnr_db();
        eprintln!(
            "  frame {i}: Y match {:.2}% / PSNR {:.2} dB (max diff {}); \
                 U match {:.2}% / PSNR {:.2} dB; V match {:.2}% / PSNR {:.2} dB",
            dy.match_pct(),
            psnr_y,
            dy.max_abs_diff,
            du.match_pct(),
            psnr_u,
            dv.match_pct(),
            psnr_v,
        );
        agg_y.merge(dy);
        agg_u.merge(du);
        agg_v.merge(dv);
    }

    eprintln!(
        "[{:?}] {}: decoded {} of {} frames; aggregate Y PSNR {:.2} dB ({:.2}% match), \
         U PSNR {:.2} dB ({:.2}% match), V PSNR {:.2} dB ({:.2}% match)",
        case.tier,
        case.name,
        outcomes.len(),
        case.n_frames,
        agg_y.psnr_db(),
        agg_y.match_pct(),
        agg_u.psnr_db(),
        agg_u.match_pct(),
        agg_v.psnr_db(),
        agg_v.match_pct(),
    );

    match case.tier {
        Tier::BitExact => {
            let total = agg_y.total_pixels + agg_u.total_pixels + agg_v.total_pixels;
            let exact = agg_y.exact_pixels + agg_u.exact_pixels + agg_v.exact_pixels;
            assert_eq!(
                exact, total,
                "{}: not bit-exact (Y max diff {}, U max diff {}, V max diff {})",
                case.name, agg_y.max_abs_diff, agg_u.max_abs_diff, agg_v.max_abs_diff
            );
        }
        Tier::MinPsnr { y, uv } => {
            for (name, plane, floor) in [("Y", agg_y, y), ("U", agg_u, uv), ("V", agg_v, uv)] {
                assert!(
                    plane.psnr_db() >= floor,
                    "{}: {name} PSNR {:.2} dB below {floor} dB",
                    case.name,
                    plane.psnr_db()
                );
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Per-fixture tests
// ---------------------------------------------------------------------------

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_tiny_i_only_176x144() {
    evaluate(&CorpusCase {
        name: "tiny-i-only-176x144",
        width: 176,
        height: 144,
        n_frames: 1,
        tier: Tier::BitExact,
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_i_frame_then_p_frame_176x144() {
    evaluate(&CorpusCase {
        name: "i-frame-then-p-frame-176x144",
        width: 176,
        height: 144,
        n_frames: 2,
        tier: Tier::MinPsnr { y: 68.0, uv: 50.0 },
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_i_only_352x288_cif() {
    evaluate(&CorpusCase {
        name: "i-only-352x288-cif",
        width: 352,
        height: 288,
        n_frames: 1,
        tier: Tier::MinPsnr { y: 72.0, uv: 50.0 },
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_qscale_low_352x288() {
    evaluate(&CorpusCase {
        name: "qscale-low-352x288",
        width: 352,
        height: 288,
        n_frames: 1,
        tier: Tier::MinPsnr { y: 65.0, uv: 62.0 },
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_qscale_high_352x288() {
    evaluate(&CorpusCase {
        name: "qscale-high-352x288",
        width: 352,
        height: 288,
        n_frames: 1,
        // High quantization still diverges substantially (Y/U/V 27.61/30.00/30.78 dB).
        tier: Tier::MinPsnr { y: 25.0, uv: 27.0 },
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_intra_pred_active_352x288() {
    evaluate(&CorpusCase {
        name: "intra-pred-active-352x288",
        width: 352,
        height: 288,
        n_frames: 1,
        tier: Tier::MinPsnr { y: 66.0, uv: 65.0 },
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_gop_30_352x288() {
    evaluate(&CorpusCase {
        name: "gop-30-352x288",
        width: 352,
        height: 288,
        n_frames: 6,
        tier: Tier::MinPsnr { y: 72.0, uv: 50.0 },
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_motion_pan_352x288() {
    evaluate(&CorpusCase {
        name: "motion-pan-352x288",
        width: 352,
        height: 288,
        n_frames: 4,
        tier: Tier::MinPsnr { y: 50.0, uv: 54.0 },
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_with_skip_mbs_352x288() {
    evaluate(&CorpusCase {
        name: "with-skip-mbs-352x288",
        width: 352,
        height: 288,
        n_frames: 5,
        tier: Tier::MinPsnr { y: 73.0, uv: 64.0 },
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_fourcc_div3() {
    evaluate(&CorpusCase {
        name: "fourcc-DIV3",
        width: 176,
        height: 144,
        n_frames: 1,
        tier: Tier::BitExact,
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_fourcc_div4() {
    evaluate(&CorpusCase {
        name: "fourcc-DIV4",
        width: 176,
        height: 144,
        n_frames: 1,
        tier: Tier::BitExact,
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_fourcc_dvx3() {
    evaluate(&CorpusCase {
        name: "fourcc-DVX3",
        width: 176,
        height: 144,
        n_frames: 1,
        tier: Tier::BitExact,
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_fourcc_ap41() {
    evaluate(&CorpusCase {
        name: "fourcc-AP41",
        width: 176,
        height: 144,
        n_frames: 1,
        tier: Tier::BitExact,
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_fourcc_mp43() {
    evaluate(&CorpusCase {
        name: "fourcc-MP43",
        width: 176,
        height: 144,
        n_frames: 1,
        tier: Tier::BitExact,
    });
}

#[test]
#[ignore = "requires the separate docs/video/msmpeg4-fixtures checkout"]
fn corpus_fourcc_col1() {
    evaluate(&CorpusCase {
        name: "fourcc-COL1",
        width: 176,
        height: 144,
        n_frames: 1,
        tier: Tier::BitExact,
    });
}
