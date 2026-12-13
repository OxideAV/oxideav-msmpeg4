//! Registry-facing MS-MPEG4 encoders (v1 / v2 / v3): wraps the
//! picture-level [`crate::enc`] frame encoders in the
//! [`oxideav_core::Encoder`] frame-to-packet contract, and exposes the
//! crate's direct factory endpoints [`make_encoder`] (v3, the
//! historical name) and [`make_encoder_v1`] / [`make_encoder_v2`].
//!
//! The encoder is a classic I/P GOP machine: the first frame (and
//! every `gop`-th frame after it) is coded as a v3 I-frame, everything
//! else as a P-frame referencing the **decoder-side reconstruction**
//! of the previous frame — after emitting each packet the encoder
//! decodes its own bytes through [`crate::picture::decode_picture`],
//! so encoder and decoder prediction state can never drift.
//!
//! Recognised [`CodecOptions`](oxideav_core::CodecOptions) keys (all optional):
//!
//! | key               | meaning                          | default |
//! |-------------------|----------------------------------|---------|
//! | `quant`           | frame quantiser, 1..=31 (initial QP when `bitrate` is set) | 4 |
//! | `gop`             | keyframe interval (1 = all-intra)| 12      |
//! | `mv_search_range` | half-pel search radius, 0..=63   | 8       |
//! | `scene_cut`       | % of intra MBs that upgrades a P-frame to a fresh I-frame (0 = off) | 60 |
//! | `bitrate`         | target bits/second (0 = constant-quant mode) | 0 |
//!
//! **Scene-cut policy.** When a P-frame's macroblock census
//! ([`crate::enc::PFrameStats`]) reports more than `scene_cut`% of the
//! frame refusing inter coding (the per-MB intra-in-P decision), the
//! packet is discarded and the frame re-encoded as an I-frame: a frame
//! that is mostly intra anyway is cheaper and cleaner as a keyframe,
//! and the GOP clock restarts at the cut.
//!
//! **Rate control.** With `bitrate` set, the encoder targets
//! `bitrate / fps` bits per frame (`fps` from
//! `CodecParameters::frame_rate`, defaulting to 25) with the classic
//! GOP split — I-frames get [`I_BUDGET_WEIGHT`]× a P-frame's budget,
//! normalised so a whole GOP still averages the per-frame target. A
//! virtual buffer integrates the running over/under-spend and drains
//! into each frame's adjusted target; the per-frame QP is settled by
//! bounded re-encode trials (at most [`RC_MAX_TRIALS`]) plus a gentle
//! ±1 drift for the next frame. All of it sits above the picture
//! encoders, so every emitted packet is still decoder-verified in-loop
//! by the recon step in `send_frame`.

use std::collections::VecDeque;

use oxideav_core::bits::BitReader;
use oxideav_core::packet::PacketFlags;
use oxideav_core::{
    CodecId, CodecParameters, Encoder, Error, Frame, Packet, Result, TimeBase, VideoFrame,
};

use crate::enc::{
    EncoderConfig, encode_iframe_v1v2, encode_iframe_v3_opts, encode_pframe_v1v2_with_stats,
    encode_pframe_v3_with_stats,
};
use crate::header::PictureType;
use crate::picture::{MsV1V2Version, Picture, PictureDims, decode_picture_v1v2};

/// Which MS-MPEG4 bitstream version an encoder instance emits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EncVersion {
    V1,
    V2,
    V3,
}

impl EncVersion {
    fn codec_id(self) -> &'static str {
        match self {
            Self::V1 => crate::CODEC_ID_V1,
            Self::V2 => crate::CODEC_ID_V2,
            Self::V3 => crate::CODEC_ID_V3,
        }
    }
}

/// Direct factory endpoint (crate convention alongside the registry
/// path): build a boxed MS-MPEG4 **v3** encoder from codec parameters.
/// `params.width` / `params.height` are required (MS-MPEG4 carries no
/// dimensions in the bitstream — the container transports them).
pub fn make_encoder(params: &CodecParameters) -> Result<Box<dyn Encoder>> {
    MsMpeg4Encoder::boxed(params, EncVersion::V3)
}

/// Direct factory endpoint for the MS-MPEG4 **v1** (`MP41` / `MPG4`)
/// encoder. Same parameter contract as [`make_encoder`].
pub fn make_encoder_v1(params: &CodecParameters) -> Result<Box<dyn Encoder>> {
    MsMpeg4Encoder::boxed(params, EncVersion::V1)
}

/// Direct factory endpoint for the MS-MPEG4 **v2** (`MP42`) encoder.
/// Same parameter contract as [`make_encoder`].
pub fn make_encoder_v2(params: &CodecParameters) -> Result<Box<dyn Encoder>> {
    MsMpeg4Encoder::boxed(params, EncVersion::V2)
}

/// Parse a small positive integer option with a default and an
/// inclusive validity range.
fn int_option(params: &CodecParameters, key: &str, default: u32, lo: u32, hi: u32) -> Result<u32> {
    match params.options.get(key) {
        None => Ok(default),
        Some(raw) => {
            let v: u32 = raw.parse().map_err(|_| {
                Error::invalid(format!(
                    "msmpeg4v3 encoder: option {key}={raw} is not an integer"
                ))
            })?;
            if !(lo..=hi).contains(&v) {
                return Err(Error::invalid(format!(
                    "msmpeg4v3 encoder: option {key}={v} out of range {lo}..={hi}"
                )));
            }
            Ok(v)
        }
    }
}

/// I-frame budget weight for the rate controller: an I-frame is
/// allowed this multiple of a P-frame's bit budget (H.263 TMN-lineage
/// ratio), with the GOP-wide average normalised back to the per-frame
/// target.
#[doc(hidden)]
pub const I_BUDGET_WEIGHT: f64 = 4.0;

/// Maximum number of re-encode trials the rate controller spends
/// settling one frame's QP.
#[doc(hidden)]
pub const RC_MAX_TRIALS: u32 = 3;

/// Frame-level rate-controller state (present only when the `bitrate`
/// option is set).
struct RateControl {
    /// Average bit budget per frame (`bitrate / fps`).
    bits_per_frame: f64,
    /// Virtual buffer: integral of (actual − target) bits so far.
    /// Positive = over-spent; drained into later frames' targets.
    buffer: f64,
    /// Current quantiser, persisted across frames.
    qp: u8,
}

impl RateControl {
    /// Per-frame-type bit target: P-frames get `Tp = B·N / (N−1+w)`,
    /// I-frames `w·Tp`, so a GOP of length `N` with one I-frame
    /// averages exactly the per-frame budget `B`.
    fn type_target(&self, is_key: bool, gop: u32) -> f64 {
        let n = gop.max(1) as f64;
        let tp = self.bits_per_frame * n / (n - 1.0 + I_BUDGET_WEIGHT);
        if is_key { tp * I_BUDGET_WEIGHT } else { tp }
    }

    /// Buffer-adjusted target for the next frame: drain 1/8 of the
    /// accumulated over/under-spend, clamped to keep the target sane
    /// against pathological buffer excursions.
    fn adjusted_target(&self, type_target: f64) -> f64 {
        (type_target - self.buffer * 0.125).clamp(type_target * 0.25, type_target * 4.0)
    }
}

struct MsMpeg4Encoder {
    codec_id: CodecId,
    version: EncVersion,
    output_params: CodecParameters,
    dims: PictureDims,
    config: EncoderConfig,
    /// Rate controller (None = constant-quant mode).
    rc: Option<RateControl>,
    /// Keyframe interval: 1 = every frame intra.
    gop: u32,
    /// Scene-cut threshold: intra-MB percentage above which a P-frame
    /// is upgraded to an I-frame (0 = policy disabled).
    scene_cut: u32,
    /// Frames emitted since (and including) the last I-frame.
    frames_since_key: u32,
    /// Decoder-side reconstruction of the previously emitted frame.
    last_recon: Option<Picture>,
    queue: VecDeque<Packet>,
}

impl MsMpeg4Encoder {
    fn boxed(params: &CodecParameters, version: EncVersion) -> Result<Box<dyn Encoder>> {
        let (w, h) = match (params.width, params.height) {
            (Some(w), Some(h)) if w > 0 && h > 0 => (w, h),
            _ => {
                return Err(Error::invalid(
                    "msmpeg4v3 encoder: CodecParameters must carry non-zero \
                     width/height (MS-MPEG4 streams do not transport dimensions; \
                     the container does)",
                ));
            }
        };
        let dims = PictureDims::new(w, h)?;
        let quant = int_option(params, "quant", 4, 1, 31)?;
        let gop = int_option(params, "gop", 12, 1, 600)?;
        let mv_search_range = int_option(params, "mv_search_range", 8, 0, 63)?;
        let scene_cut = int_option(params, "scene_cut", 60, 0, 100)?;
        let bitrate = int_option(params, "bitrate", 0, 0, 100_000_000)?;
        if bitrate != 0 && bitrate < 1_000 {
            return Err(Error::invalid(format!(
                "msmpeg4v3 encoder: option bitrate={bitrate} below the 1000 bit/s floor"
            )));
        }
        let rc = (bitrate != 0).then(|| {
            let fps = params
                .frame_rate
                .map(|r| r.num as f64 / r.den as f64)
                .filter(|f| *f > 0.0)
                .unwrap_or(25.0);
            RateControl {
                bits_per_frame: bitrate as f64 / fps,
                buffer: 0.0,
                qp: quant as u8,
            }
        });

        let mut output_params = params.clone();
        output_params.codec_id = CodecId::new(version.codec_id());
        Ok(Box::new(Self {
            codec_id: CodecId::new(version.codec_id()),
            version,
            output_params,
            dims,
            config: EncoderConfig {
                quant: quant as u8,
                mv_search_range: mv_search_range as u8,
            },
            rc,
            gop,
            scene_cut,
            frames_since_key: 0,
            last_recon: None,
            queue: VecDeque::new(),
        }))
    }

    /// Copy a 3-plane YUV420 [`VideoFrame`] into the MB-aligned
    /// [`Picture`] layout the picture encoder consumes, replicating the
    /// right/bottom edge pels into the padding region (the standard
    /// padding choice — it adds no artificial high-frequency energy at
    /// the picture boundary).
    fn frame_to_picture(&self, vf: &VideoFrame) -> Result<Picture> {
        if vf.planes.len() != 3 {
            return Err(Error::invalid(format!(
                "msmpeg4v3 encoder: expected 3 YUV420 planes, got {}",
                vf.planes.len()
            )));
        }
        let mut pic = Picture::alloc(self.dims, PictureType::I);
        let w = self.dims.width as usize;
        let h = self.dims.height as usize;
        let cw = w.div_ceil(2);
        let chh = h.div_ceil(2);
        copy_plane(
            &vf.planes[0].data,
            vf.planes[0].stride,
            w,
            h,
            &mut pic.y,
            pic.y_stride,
        )?;
        copy_plane(
            &vf.planes[1].data,
            vf.planes[1].stride,
            cw,
            chh,
            &mut pic.cb,
            pic.c_stride,
        )?;
        copy_plane(
            &vf.planes[2].data,
            vf.planes[2].stride,
            cw,
            chh,
            &mut pic.cr,
            pic.c_stride,
        )?;
        Ok(pic)
    }

    /// Encode one picture, returning `(bytes, is_keyframe)`. A frame
    /// not forced intra is first encoded as a P-frame; if its MB
    /// census crosses the `scene_cut` intra-percentage threshold, the
    /// P packet is discarded and the frame re-encoded as an I-frame
    /// (the caller restarts the GOP clock off the returned flag).
    fn encode_frame_bytes(
        &self,
        input: &Picture,
        force_key: bool,
        quant: u8,
    ) -> Result<(Vec<u8>, bool)> {
        let config = EncoderConfig {
            quant,
            ..self.config
        };
        let v1v2 = match self.version {
            EncVersion::V1 => Some(MsV1V2Version::V1),
            EncVersion::V2 => Some(MsV1V2Version::V2),
            EncVersion::V3 => None,
        };
        // First frame of the whole encode: v3 I-frames carry the
        // 5-bit per-sequence extension (spec/99 §2.2; round 420).
        let first_of_sequence = self.last_recon.is_none();
        let encode_i = |input: &Picture| match v1v2 {
            None => encode_iframe_v3_opts(input, self.dims, &config, first_of_sequence),
            Some(v) => encode_iframe_v1v2(input, self.dims, &config, v),
        };
        if force_key {
            return Ok((encode_i(input)?, true));
        }
        let reference = self
            .last_recon
            .as_ref()
            .expect("P-frame requested without a reference");
        let (bytes, stats) = match v1v2 {
            None => encode_pframe_v3_with_stats(input, reference, self.dims, &config)?,
            Some(v) => encode_pframe_v1v2_with_stats(input, reference, self.dims, &config, v)?,
        };
        if self.scene_cut > 0
            && stats.intra_mbs as u64 * 100 > stats.total_mbs as u64 * self.scene_cut as u64
        {
            return Ok((encode_i(input)?, true));
        }
        Ok((bytes, false))
    }

    /// Rate-controlled wrapper around [`Self::encode_frame_bytes`]:
    /// settles the frame's QP with bounded re-encode trials against
    /// the buffer-adjusted bit target, then books the spend into the
    /// virtual buffer and drifts the persistent QP ±1 for the next
    /// frame. Constant-quant mode passes straight through.
    fn rate_controlled_encode(
        &mut self,
        input: &Picture,
        force_key: bool,
    ) -> Result<(Vec<u8>, bool)> {
        let Some(rc) = self.rc.as_ref() else {
            return self.encode_frame_bytes(input, force_key, self.config.quant);
        };
        let mut qp = rc.qp;
        let mut trial = self.encode_frame_bytes(input, force_key, qp)?;
        for _ in 0..RC_MAX_TRIALS {
            let rc = self.rc.as_ref().expect("checked above");
            // The frame type is known only after the first trial (the
            // scene-cut policy may upgrade a P to an I), so the target
            // is re-derived per trial from the actual outcome.
            let adj = rc.adjusted_target(rc.type_target(trial.1, self.gop));
            let bits = (trial.0.len() * 8) as f64;
            let step = ((qp as f64 * 0.25).ceil() as u8).max(1);
            let next_qp = if bits > adj * 1.3 && qp < 31 {
                qp.saturating_add(step).min(31)
            } else if bits < adj * 0.6 && qp > 1 {
                qp.saturating_sub(step).max(1)
            } else {
                break;
            };
            if next_qp == qp {
                break;
            }
            qp = next_qp;
            trial = self.encode_frame_bytes(input, force_key, qp)?;
        }
        let (bytes, is_key) = trial;
        let bits = (bytes.len() * 8) as f64;
        let gop = self.gop;
        let rc = self.rc.as_mut().expect("checked above");
        let t_type = rc.type_target(is_key, gop);
        let adj = rc.adjusted_target(t_type);
        rc.buffer += bits - t_type;
        // Gentle drift so the next frame starts near the right QP even
        // when this frame landed inside the re-encode dead-band.
        rc.qp = if bits > adj * 1.15 {
            (qp + 1).min(31)
        } else if bits < adj * 0.85 {
            qp.saturating_sub(1).max(1)
        } else {
            qp
        };
        Ok((bytes, is_key))
    }
}

/// Copy `w × h` pels from a source plane into the destination plane,
/// replicating the last source column/row across the MB-alignment
/// padding.
fn copy_plane(
    src: &[u8],
    src_stride: usize,
    w: usize,
    h: usize,
    dst: &mut [u8],
    dst_stride: usize,
) -> Result<()> {
    if w == 0 || h == 0 || src_stride < w || src.len() < (h - 1) * src_stride + w {
        return Err(Error::invalid(
            "msmpeg4v3 encoder: video plane smaller than the stream dimensions",
        ));
    }
    let dst_h = dst.len() / dst_stride;
    for y in 0..dst_h {
        let sy = y.min(h - 1);
        let src_row = &src[sy * src_stride..sy * src_stride + w];
        let dst_row = &mut dst[y * dst_stride..(y + 1) * dst_stride];
        dst_row[..w].copy_from_slice(src_row);
        let edge = src_row[w - 1];
        for d in dst_row[w..].iter_mut() {
            *d = edge;
        }
    }
    Ok(())
}

impl Encoder for MsMpeg4Encoder {
    fn codec_id(&self) -> &CodecId {
        &self.codec_id
    }

    fn output_params(&self) -> &CodecParameters {
        &self.output_params
    }

    fn send_frame(&mut self, frame: &Frame) -> Result<()> {
        let vf = match frame {
            Frame::Video(vf) => vf,
            _ => {
                return Err(Error::invalid("msmpeg4v3 encoder: expected a video frame"));
            }
        };
        let input = self.frame_to_picture(vf)?;

        let force_key = self.last_recon.is_none() || self.frames_since_key >= self.gop;
        let (bytes, is_key) = self.rate_controlled_encode(&input, force_key)?;
        let v1v2 = match self.version {
            EncVersion::V1 => Some(MsV1V2Version::V1),
            EncVersion::V2 => Some(MsV1V2Version::V2),
            EncVersion::V3 => None,
        };

        // Decode our own bytes so the next P-frame references exactly
        // what a decoder will hold (no encoder/decoder drift possible).
        let mut br = BitReader::new(&bytes);
        let first_of_sequence = self.last_recon.is_none();
        let recon = match v1v2 {
            None => crate::picture::decode_picture_opts(
                &mut br,
                self.dims,
                self.last_recon.as_ref(),
                crate::picture::AcSelection::default(),
                first_of_sequence,
            )?,
            Some(v) => decode_picture_v1v2(&mut br, self.dims, v, self.last_recon.as_ref())?,
        };
        self.last_recon = Some(recon);
        self.frames_since_key = if is_key { 1 } else { self.frames_since_key + 1 };

        let time_base = self
            .output_params
            .frame_rate
            .map(|r| TimeBase::new(r.den, r.num))
            .unwrap_or(TimeBase::MILLIS);
        let mut pkt = Packet::new(0, time_base, bytes);
        pkt.pts = vf.pts;
        pkt.dts = vf.pts;
        pkt.flags = PacketFlags {
            keyframe: is_key,
            ..PacketFlags::default()
        };
        self.queue.push_back(pkt);
        Ok(())
    }

    fn receive_packet(&mut self) -> Result<Packet> {
        self.queue.pop_front().ok_or(Error::NeedMore)
    }

    fn flush(&mut self) -> Result<()> {
        // Intra/inter-only codec with no frame delay: nothing buffered
        // beyond the already-queued packets. Reset the GOP state so a
        // reused encoder restarts on a keyframe, and the rate
        // controller so a reused encoder is deterministic.
        self.last_recon = None;
        self.frames_since_key = 0;
        if let Some(rc) = self.rc.as_mut() {
            rc.buffer = 0.0;
            rc.qp = self.config.quant;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params(w: u32, h: u32) -> CodecParameters {
        let mut p = CodecParameters::video(CodecId::new("msmpeg4v3"));
        p.width = Some(w);
        p.height = Some(h);
        p
    }

    fn test_frame(w: usize, h: usize, shift: usize) -> VideoFrame {
        let cw = w.div_ceil(2);
        let chh = h.div_ceil(2);
        let mut y = vec![0u8; w * h];
        for j in 0..h {
            for i in 0..w {
                y[j * w + i] = (((i + shift) * 3 + j * 2) % 200 + 20) as u8;
            }
        }
        VideoFrame {
            pts: Some(shift as i64),
            planes: vec![
                oxideav_core::VideoPlane { stride: w, data: y },
                oxideav_core::VideoPlane {
                    stride: cw,
                    data: vec![120u8; cw * chh],
                },
                oxideav_core::VideoPlane {
                    stride: cw,
                    data: vec![136u8; cw * chh],
                },
            ],
        }
    }

    #[test]
    fn encoder_requires_dimensions() {
        let p = CodecParameters::video(CodecId::new("msmpeg4v3"));
        assert!(make_encoder(&p).is_err());
    }

    #[test]
    fn encoder_rejects_bad_options() {
        let mut p = params(32, 32);
        p.options.insert("quant", "0");
        assert!(make_encoder(&p).is_err());
        let mut p = params(32, 32);
        p.options.insert("quant", "wat");
        assert!(make_encoder(&p).is_err());
    }

    #[test]
    fn gop_machine_emits_i_then_p_then_i_at_interval() {
        let mut p = params(48, 32);
        p.options.insert("gop", "3");
        p.options.insert("quant", "3");
        let mut enc = make_encoder(&p).unwrap();
        let mut keyflags = Vec::new();
        for n in 0..7usize {
            enc.send_frame(&Frame::Video(test_frame(48, 32, n)))
                .unwrap();
            let pkt = enc.receive_packet().unwrap();
            assert_eq!(pkt.pts, Some(n as i64));
            keyflags.push(pkt.flags.keyframe);
        }
        assert_eq!(
            keyflags,
            vec![true, false, false, true, false, false, true],
            "gop=3 keyframe cadence"
        );
        assert!(matches!(enc.receive_packet(), Err(Error::NeedMore)));
    }

    #[test]
    fn encoded_stream_decodes_through_registered_decoder_path() {
        // Encoder packets → picture::decode_picture chain (the same
        // decode path the registered decoder drives) must reconstruct
        // each frame within the quantiser loss bound.
        let mut p = params(48, 48);
        p.options.insert("quant", "2");
        let mut enc = make_encoder(&p).unwrap();
        let dims = PictureDims::new(48, 48).unwrap();
        let mut last: Option<Picture> = None;
        for n in 0..4usize {
            let vf = test_frame(48, 48, n * 2);
            enc.send_frame(&Frame::Video(vf.clone())).unwrap();
            let pkt = enc.receive_packet().unwrap();
            let mut br = BitReader::new(&pkt.data);
            let out = crate::picture::decode_picture_opts(
                &mut br,
                dims,
                last.as_ref(),
                crate::picture::AcSelection::default(),
                n == 0,
            )
            .unwrap();
            // Compare the visible region against the source frame.
            let mut sum = 0u64;
            for j in 0..48 {
                for i in 0..48 {
                    let a = out.y[j * out.y_stride + i] as i64;
                    let b = vf.planes[0].data[j * 48 + i] as i64;
                    sum += (a - b).unsigned_abs();
                }
            }
            let mae = sum as f64 / (48.0 * 48.0);
            assert!(mae < 3.0, "frame {n}: luma MAE {mae} too large");
            last = Some(out);
        }
    }

    /// A visually unrelated, smooth second scene (low intra activity,
    /// useless MC from the `test_frame` family).
    fn other_scene_frame(w: usize, h: usize, pts: i64) -> VideoFrame {
        let cw = w.div_ceil(2);
        let chh = h.div_ceil(2);
        let mut y = vec![0u8; w * h];
        for j in 0..h {
            for i in 0..w {
                y[j * w + i] = ((i / 4 + j / 2) % 90 + 150) as u8;
            }
        }
        VideoFrame {
            pts: Some(pts),
            planes: vec![
                oxideav_core::VideoPlane { stride: w, data: y },
                oxideav_core::VideoPlane {
                    stride: cw,
                    data: vec![90u8; cw * chh],
                },
                oxideav_core::VideoPlane {
                    stride: cw,
                    data: vec![170u8; cw * chh],
                },
            ],
        }
    }

    #[test]
    fn scene_cut_upgrades_pframe_to_keyframe() {
        let mut p = params(64, 64);
        p.options.insert("gop", "100");
        p.options.insert("quant", "4");
        let mut enc = make_encoder(&p).unwrap();
        let mut keyflags = Vec::new();
        for n in 0..6usize {
            let f = if n < 3 {
                Frame::Video(test_frame(64, 64, n))
            } else {
                Frame::Video(other_scene_frame(64, 64, n as i64))
            };
            enc.send_frame(&f).unwrap();
            keyflags.push(enc.receive_packet().unwrap().flags.keyframe);
        }
        assert_eq!(
            keyflags,
            vec![true, false, false, true, false, false],
            "hard cut at frame 3 must restart the GOP on a keyframe"
        );
    }

    #[test]
    fn scene_cut_zero_disables_the_policy() {
        let mut p = params(64, 64);
        p.options.insert("gop", "100");
        p.options.insert("quant", "4");
        p.options.insert("scene_cut", "0");
        let mut enc = make_encoder(&p).unwrap();
        let mut keyflags = Vec::new();
        for n in 0..5usize {
            let f = if n < 3 {
                Frame::Video(test_frame(64, 64, n))
            } else {
                Frame::Video(other_scene_frame(64, 64, n as i64))
            };
            enc.send_frame(&f).unwrap();
            keyflags.push(enc.receive_packet().unwrap().flags.keyframe);
        }
        assert_eq!(
            keyflags,
            vec![true, false, false, false, false],
            "scene_cut=0 must never upgrade P-frames"
        );
    }

    /// Evolving busy texture: substantial fresh detail every frame, so
    /// the per-frame spend genuinely responds to QP across the whole
    /// 1..=31 range (a merely-translated pattern collapses to cheap MC
    /// residuals and saturates the controller at qp=1).
    fn busy_frame(w: usize, h: usize, n: usize) -> VideoFrame {
        let cw = w.div_ceil(2);
        let chh = h.div_ceil(2);
        let mut y = vec![0u8; w * h];
        for j in 0..h {
            for i in 0..w {
                let a = (i * 7 + j * 13 + n * 31) % 251;
                let b = ((i + n) * (j + 7) / 5) % 89;
                y[j * w + i] = ((a + b) % 200 + 25) as u8;
            }
        }
        let mut cb = vec![0u8; cw * chh];
        let mut cr = vec![0u8; cw * chh];
        for j in 0..chh {
            for i in 0..cw {
                cb[j * cw + i] = ((i * 3 + j + n * 17) % 120 + 60) as u8;
                cr[j * cw + i] = ((i + j * 3 + n * 11) % 120 + 80) as u8;
            }
        }
        VideoFrame {
            pts: Some(n as i64),
            planes: vec![
                oxideav_core::VideoPlane { stride: w, data: y },
                oxideav_core::VideoPlane {
                    stride: cw,
                    data: cb,
                },
                oxideav_core::VideoPlane {
                    stride: cw,
                    data: cr,
                },
            ],
        }
    }

    /// Drive `frames` frames of [`busy_frame`] through an encoder
    /// built from `p`, returning per-frame packet sizes in bytes.
    fn run_sizes(p: &CodecParameters, frames: usize) -> Vec<usize> {
        let mut enc = make_encoder(p).unwrap();
        let mut sizes = Vec::new();
        for n in 0..frames {
            enc.send_frame(&Frame::Video(busy_frame(64, 64, n)))
                .unwrap();
            sizes.push(enc.receive_packet().unwrap().data.len());
        }
        sizes
    }

    #[test]
    fn rate_control_converges_on_the_frame_budget() {
        // 400 kbit/s at the default 25 fps = 16000 bits = 2000 bytes
        // per frame on average — mid-range for this content (the
        // constant-quant sweep spans ~440 B/frame at q=31 to ~7.7 kB
        // at q=1), so the controller has to settle a real QP.
        let mut p = params(64, 64);
        p.options.insert("bitrate", "400000");
        p.options.insert("gop", "10");
        let sizes = run_sizes(&p, 40);
        // Steady state (skip the two startup GOPs): the mean spend
        // must land within 25% of the budget.
        let steady = &sizes[20..];
        let mean = steady.iter().sum::<usize>() as f64 / steady.len() as f64;
        assert!(
            (mean - 2000.0).abs() < 500.0,
            "steady-state mean {mean:.0} B/frame vs 2000 B budget"
        );
    }

    #[test]
    fn rate_control_tracks_widely_different_targets() {
        let mut lo = params(64, 64);
        lo.options.insert("bitrate", "100000"); // 500 B/frame
        lo.options.insert("gop", "10");
        let mut hi = params(64, 64);
        hi.options.insert("bitrate", "800000"); // 4000 B/frame
        hi.options.insert("gop", "10");
        let lo_sizes = run_sizes(&lo, 30);
        let hi_sizes = run_sizes(&hi, 30);
        let lo_total: usize = lo_sizes[10..].iter().sum();
        let hi_total: usize = hi_sizes[10..].iter().sum();
        assert!(
            hi_total > lo_total * 3,
            "8x bitrate should spend several times more bits \
             (lo={lo_total}, hi={hi_total})"
        );
        let lo_mean = lo_total as f64 / 20.0;
        let hi_mean = hi_total as f64 / 20.0;
        assert!(
            (lo_mean - 500.0).abs() < 250.0,
            "lo mean {lo_mean:.0} B/frame vs 500 B budget"
        );
        assert!(
            (hi_mean - 4000.0).abs() < 1400.0,
            "hi mean {hi_mean:.0} B/frame vs 4000 B budget"
        );
    }

    #[test]
    fn rate_control_rejects_sub_floor_bitrate() {
        let mut p = params(32, 32);
        p.options.insert("bitrate", "500");
        assert!(make_encoder(&p).is_err());
    }

    #[test]
    fn flush_restarts_on_a_keyframe() {
        let p = params(32, 32);
        let mut enc = make_encoder(&p).unwrap();
        enc.send_frame(&Frame::Video(test_frame(32, 32, 0)))
            .unwrap();
        enc.send_frame(&Frame::Video(test_frame(32, 32, 1)))
            .unwrap();
        let first = enc.receive_packet().unwrap();
        let second = enc.receive_packet().unwrap();
        assert!(first.flags.keyframe && !second.flags.keyframe);
        enc.flush().unwrap();
        enc.send_frame(&Frame::Video(test_frame(32, 32, 2)))
            .unwrap();
        let after = enc.receive_packet().unwrap();
        assert!(after.flags.keyframe, "post-flush frame must be intra");
    }
}
