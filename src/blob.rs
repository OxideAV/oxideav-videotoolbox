//! VT decoder/encoder for "blob" codecs (one frame = one self-contained payload).
//!
//! H.264 and HEVC stream parameter sets out-of-band and decode frames built
//! from one or more NAL units. JPEG and ProRes are simpler: each compressed
//! frame is a self-contained byte blob, and the format description is built
//! from `CMVideoFormatDescriptionCreate(width, height, codecType)` — no
//! parameter-set extraction is involved.
//!
//! This module factors out the common decode + encode pipeline behind a
//! generic codec-type tag so JPEG (`'jpeg'`), the six ProRes fourccs
//! (`apco / apcs / apcn / apch / ap4h / ap4x`), and MPEG-2 video (`'mp2v'`,
//! decode-only) share a single `VTDecompressionSession` /
//! `VTCompressionSession` driver.
//!
//! By default the decoder accepts whole-frame `Packet`s; the encoder
//! produces whole-frame `Packet`s. Annex-B start-code handling that
//! H.264/HEVC need is absent here — frames are byte-for-byte what VT
//! consumed/emitted. MPEG-2 is the exception: its input is an *elementary*
//! stream, so the decoder uses a `FrameSplit::Mpeg2Es` framer to carve
//! per-picture access units before submission.
//!
//! Output description: before the first frame the decoder states the
//! container's picture size and the negotiated label; every decoded
//! picture then carries the geometry VideoToolbox delivered it in, and
//! the first picture of a different shape (an MJPEG stream switching
//! size, a VP9 / AV1 key frame at a new resolution, a new MPEG-2
//! sequence header) is preceded by one `Frame::StreamParams` event and
//! one `output_params_generation` bump.

use std::collections::VecDeque;
use std::ffi::c_void;
use std::sync::{Arc, Mutex};

use oxideav_core::{
    CodecId, CodecParameters, ColorRange, ColorSignal, Decoder, Encoder, Error, Frame, Packet,
    PixelFormat, Result, VideoFrame,
};

use crate::encoder::{
    Encoded, HardwareMode, TICKS_PER_SECOND, build_hw_spec_dict, cm_format_error,
    frame_duration_us, frame_time, i420_to_nv12_pixel_buffer, input_pixel_format,
    parse_constant_bit_rate, parse_data_rate_limits, parse_hardware_mode, parse_keyframe_interval,
    parse_keyframe_interval_duration, resolve_expected_frame_rate, vt_decode_error, vt_error,
    vt_session_error,
};
use crate::nalparse::layout_label;
use crate::pixbuf;
use crate::shape::{Shape, ShapeTracker};
use crate::sys::{
    self, CMSampleTimingInfo, CMTime, K_CV_PIXEL_BUFFER_LOCK_FLAGS_READ_ONLY, K_OS_STATUS_NO_ERROR,
    cf_number_i32, cf_string,
};

// ─────────────────────────── libc shim ────────────────────────────────────────

unsafe fn libc_malloc(size: usize) -> *mut c_void {
    unsafe extern "C" {
        fn malloc(size: usize) -> *mut c_void;
    }
    unsafe { malloc(size) }
}

unsafe fn libc_free(ptr: *mut c_void) {
    unsafe extern "C" {
        fn free(ptr: *mut c_void);
    }
    unsafe { free(ptr) }
}

// ─────────────────────────── Callback state (decode) ─────────────────────────

struct DecCallbackState {
    /// Decoded frames with the label of the layout VideoToolbox handed
    /// back and the buffer's `(width, height)` (see
    /// `pixbuf::pixel_buffer_to_frame`).
    frames: VecDeque<(VideoFrame, PixelFormat, (u32, u32))>,
    /// Typed at the point of failure.
    error: Option<Error>,
    /// Status saying the session is gone (see `sys::is_session_lost`).
    lost: Option<i32>,
}

impl DecCallbackState {
    fn new() -> Arc<Mutex<Self>> {
        Arc::new(Mutex::new(Self {
            frames: VecDeque::new(),
            error: None,
            lost: None,
        }))
    }
}

unsafe extern "C" fn dec_callback(
    output_callback_ref_con: *mut c_void,
    _source_frame_ref_con: *mut c_void,
    status: i32,
    _info_flags: u32,
    image_buffer: sys::CVImageBufferRef,
    presentation_time_stamp: CMTime,
    _presentation_duration: CMTime,
) {
    let state_ptr = output_callback_ref_con as *const Mutex<DecCallbackState>;
    let state = unsafe { &*state_ptr };
    let mut guard = match state.lock() {
        Ok(g) => g,
        Err(_) => return,
    };

    if sys::is_session_lost(status) {
        guard.lost = Some(status);
        return;
    }
    if status != K_OS_STATUS_NO_ERROR {
        guard.error = Some(vt_decode_error("VT blob-decode callback", status));
        return;
    }
    if image_buffer.is_null() {
        return;
    }

    let vt = match sys::vtable() {
        Ok(v) => v,
        Err(e) => {
            guard.error = Some(Error::unsupported(format!("vtable in blob callback: {e}")));
            return;
        }
    };

    let ret = unsafe { (vt.cv_pb_lock)(image_buffer, K_CV_PIXEL_BUFFER_LOCK_FLAGS_READ_ONLY) };
    if ret != 0 {
        guard.error = Some(vt_decode_error("CVPixelBufferLockBaseAddress", ret));
        return;
    }

    let frame = unsafe { pixbuf::pixel_buffer_to_frame(vt, image_buffer) };

    unsafe { (vt.cv_pb_unlock)(image_buffer, K_CV_PIXEL_BUFFER_LOCK_FLAGS_READ_ONLY) };

    match frame {
        Ok((mut f, label, dims)) => {
            // Recover the presentation timestamp VT hands back for this
            // frame. `submit_frame` wraps `packet.pts` (or a sequential
            // decode-order counter when the packet carried none) in a
            // timescale-1 000 000 CMTime, and VT returns that same time
            // here in presentation order, so `value` is the caller's own
            // PTS number.
            f.pts = presentation_time_stamp
                .is_valid()
                .then_some(presentation_time_stamp.value);
            guard.frames.push_back((f, label, dims));
        }
        Err(e) => guard.error = Some(Error::unsupported(e)),
    }
}

/// Pixel layout a baseline / progressive JPEG frame decodes to, read
/// from its SOF segment (T.81 §B.2.2): one component → `Gray8`; three
/// components → the full-range `YuvJ4xxP` label of the luma sampling
/// factors relative to the chroma ones (`Yuv411P` for H=4, 4:4:0 is
/// reported as `YuvJ444P` like the pure-Rust decoder does). `None` for
/// anything VideoToolbox cannot deliver truthfully: precisions other
/// than 8, four-component (CMYK / YCCK) scans, lossless / hierarchical
/// processes, or a stream with no SOF.
#[doc(hidden)]
pub fn jpeg_sof_label(data: &[u8]) -> Option<PixelFormat> {
    let seg = jpeg_sof_segment(data)?;
    if seg.len() < 6 {
        return None;
    }
    let precision = seg[0];
    let nf = seg[5] as usize;
    if precision != 8 || seg.len() < 6 + 3 * nf {
        return None;
    }
    let comps: Vec<(u8, u8)> = (0..nf)
        .map(|i| (seg[6 + 3 * i + 1] >> 4, seg[6 + 3 * i + 1] & 0x0F))
        .collect();
    match nf {
        1 => Some(PixelFormat::Gray8),
        3 => {
            let (h0, v0) = comps[0];
            let chroma_full = comps[1..].iter().all(|&(h, v)| h == 1 && v == 1);
            match (h0, v0) {
                _ if comps.iter().all(|&c| c == comps[0]) => Some(PixelFormat::YuvJ444P),
                (2, 2) if chroma_full => Some(PixelFormat::YuvJ420P),
                (2, 1) if chroma_full => Some(PixelFormat::YuvJ422P),
                (4, 1) if chroma_full => Some(PixelFormat::Yuv411P),
                (1, 2) if chroma_full => Some(PixelFormat::YuvJ444P),
                _ => None,
            }
        }
        _ => None,
    }
}

/// Body (after the length field) of the first SOF segment of a JPEG
/// image when it is one of the DCT processes VideoToolbox decodes
/// (SOF0-2 Huffman, SOF9-10 arithmetic); `None` for lossless /
/// hierarchical / differential SOFs, a scan before any SOF, or no SOI.
fn jpeg_sof_segment(data: &[u8]) -> Option<&[u8]> {
    let mut pos = 2usize; // past SOI
    if data.len() < 4 || data[0] != 0xFF || data[1] != 0xD8 {
        return None;
    }
    while pos + 4 <= data.len() {
        if data[pos] != 0xFF {
            pos += 1;
            continue;
        }
        let marker = data[pos + 1];
        if marker == 0xFF {
            pos += 1;
            continue;
        }
        // Stand-alone markers (RSTn, SOI, EOI, TEM) have no length.
        if matches!(marker, 0x01 | 0xD0..=0xD9) {
            pos += 2;
            continue;
        }
        let len = u16::from_be_bytes([data[pos + 2], data[pos + 3]]) as usize;
        if len < 2 {
            return None;
        }
        let seg = &data[pos + 4..data.len().min(pos + 2 + len)];
        match marker {
            0xC0 | 0xC1 | 0xC2 | 0xC9 | 0xCA => return Some(seg),
            // Lossless / hierarchical / differential SOFs: not decodable here.
            0xC3 | 0xC5..=0xC7 | 0xCB | 0xCD..=0xCF => return None,
            // Scan data follows; a SOF must precede the first SOS.
            0xDA => return None,
            _ => {}
        }
        pos += 2 + len;
    }
    None
}

// ─────────────────────────── Frame splitting ─────────────────────────────────

/// How a `BlobDecoder` carves submitted `Packet`s into VT access units.
///
/// JPEG and ProRes are container-framed: each `Packet` is already exactly
/// one self-contained compressed frame, so the bytes pass straight through.
/// An MPEG-2 *elementary* stream is not pre-framed — a packet may carry one
/// picture, several pictures, or a sequence/GOP header followed by pictures.
/// Splitting an elementary stream into per-picture access units is intrinsic
/// bitstream framing (the codec's job, not a container's), so the splitter
/// lives in the codec bridge.
#[derive(Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
#[doc(hidden)]
pub enum FrameSplit {
    /// One `Packet` == one VT access unit (JPEG, ProRes).
    Whole,
    /// MPEG-2 elementary stream: split on picture start codes, attaching any
    /// preceding sequence/GOP/extension headers to the following picture.
    Mpeg2Es,
    /// MPEG-4 Part 2 elementary stream: split on VOP (Video Object Plane)
    /// start codes, attaching any preceding VOS / Visual Object / VO / VOL /
    /// GOV / user-data headers to the following VOP. Per ISO/IEC 14496-2,
    /// start codes are `00 00 01 xx` and the VOP start code is `xx = B6`.
    Mpeg4PartTwoEs,
    /// AV1 temporal-unit `Packet`s — submitted verbatim (one temporal unit
    /// per packet) like [`FrameSplit::Whole`], but with an additional
    /// sniffer that extracts the AV1 Sequence Header OBU from the first
    /// packet and wraps it in an `av1C` `AV1CodecConfigurationRecord` for
    /// supply via `SampleDescriptionExtensionAtoms`. VT on some hosts
    /// requires the Sequence Header out-of-band; supplying av1C here lets
    /// those hosts open the session even when the bitstream alone wouldn't
    /// have been sufficient (analogous to the MPEG-4 Part 2 ESDS path).
    Av1Whole,
}

/// Split an MPEG-2 elementary-stream buffer into per-picture access units.
///
/// MPEG-2 start codes are `00 00 01 xx`. The picture start code is
/// `00 00 01 00`. Each access unit is one picture with the headers that
/// precede it: a sequence header (`b3`, with its extensions) or GOP
/// header (`b8`) between two pictures opens the unit of the *following*
/// picture (ISO/IEC 13818-2 §6.2.1), and everything before the first
/// picture rides on the first unit. VideoToolbox accepts a
/// sequence-header-prefixed picture as a complete MPEG-2 access unit,
/// and a new sequence header is how a mid-stream size change arrives.
fn split_mpeg2_access_units(buf: &[u8]) -> Vec<&[u8]> {
    split_es_access_units(buf, |c| c == 0x00, |c| matches!(c, 0xB3 | 0xB8))
}

/// Split an MPEG-4 Part 2 elementary-stream buffer into per-VOP access units.
///
/// Per ISO/IEC 14496-2, start codes are `00 00 01 xx` and the VOP (Video
/// Object Plane) start code is `xx = B6`. The configuration headers that
/// open the unit of the VOP they precede (between two VOPs as well as
/// before the first):
///
/// * `B0` Visual Object Sequence (VOS) start
/// * `B5` Visual Object start
/// * `00..1F` Video Object start (VO)
/// * `20..2F` Video Object Layer start (VOL) — carries width/height/profile
/// * `B3` Group of VOP (GOV) start
///
/// User data (`B2`) follows the header it belongs to and rides along.
/// VideoToolbox needs the VOL (or an equivalent extradata blob) to size
/// the decoder, exactly as `split_mpeg2_access_units` carries sequence
/// headers.
fn split_mpeg4_part_two_access_units(buf: &[u8]) -> Vec<&[u8]> {
    split_es_access_units(
        buf,
        |c| c == 0xB6,
        |c| matches!(c, 0xB0 | 0xB5 | 0xB3 | 0x00..=0x2F),
    )
}

/// Per-picture access units of a start-code elementary stream: a unit
/// starts at a picture start code (`is_picture`), or earlier at the first
/// configuration header (`is_header`) since the previous picture; the
/// first unit starts at offset 0. A buffer with no picture start code is
/// handed over whole.
fn split_es_access_units(
    buf: &[u8],
    is_picture: impl Fn(u8) -> bool,
    is_header: impl Fn(u8) -> bool,
) -> Vec<&[u8]> {
    let mut starts: Vec<usize> = Vec::new();
    let mut header_since_picture: Option<usize> = None;
    let mut i = 0usize;
    while i + 4 <= buf.len() {
        if buf[i] == 0 && buf[i + 1] == 0 && buf[i + 2] == 1 {
            let code = buf[i + 3];
            if is_picture(code) {
                starts.push(if starts.is_empty() {
                    0
                } else {
                    header_since_picture.unwrap_or(i)
                });
                header_since_picture = None;
            } else if is_header(code) && !starts.is_empty() && header_since_picture.is_none() {
                header_since_picture = Some(i);
            }
            i += 4;
        } else {
            i += 1;
        }
    }
    if starts.is_empty() {
        return if buf.is_empty() {
            Vec::new()
        } else {
            vec![buf]
        };
    }
    starts
        .iter()
        .enumerate()
        .filter_map(|(idx, &start)| {
            let end = starts.get(idx + 1).copied().unwrap_or(buf.len());
            (end > start).then(|| &buf[start..end])
        })
        .collect()
}

/// Extract the MPEG-4 Part 2 configuration prefix (VOS / Visual Object / VO /
/// VOL / optionally GOV / user-data) from the leading bytes of an elementary
/// stream — everything up to (but not including) the first VOP start code
/// (`00 00 01 B6`).
///
/// Returns `None` if no VOP start code is found, or if the buffer begins with
/// a VOP (no configuration to extract). The returned slice is suitable as the
/// `DecoderSpecificInfo` payload of an MPEG-4 Part 2 ESDS configuration.
///
/// Per ISO/IEC 14496-2, the configuration headers a hardware decoder needs
/// are the VOS (`B0`) and at minimum one VOL (`20..2F`); GOV (`B3`),
/// user-data (`B2`), and the Visual Object (`B5`) headers are commonly
/// included in the same prefix and ride along.
#[doc(hidden)]
pub fn extract_mpeg4_part_two_vol(buf: &[u8]) -> Option<&[u8]> {
    let mut i = 0usize;
    while i + 4 <= buf.len() {
        if buf[i] == 0 && buf[i + 1] == 0 && buf[i + 2] == 1 && buf[i + 3] == 0xB6 {
            return if i == 0 { None } else { Some(&buf[..i]) };
        }
        i += 1;
    }
    None
}

/// Append a 4-byte BER length (always 4-byte form so the resulting blob is a
/// stable length per ISO/IEC 14496-1).
fn append_ber_length(out: &mut Vec<u8>, mut value: u32) {
    let mut bytes = [0u8; 4];
    for i in (0..4).rev() {
        bytes[i] = (value & 0x7F) as u8;
        value >>= 7;
    }
    for b in &mut bytes[..3] {
        *b |= 0x80;
    }
    out.extend_from_slice(&bytes);
}

/// Wrap an MPEG-4 Part 2 VOL configuration blob in a complete `esds` atom
/// payload (the inner bytes that go inside the ISO BMFF `esds` box) per
/// ISO/IEC 14496-1 §7.2.6 + ISO/IEC 14496-14 §5.6.
///
/// Structure:
///
/// * 4 bytes: FullBox version (`0`) + flags (`0`).
/// * `ES_Descriptor` (tag `0x03`)
///   * `ES_ID` (2 bytes BE) + flags (1 byte) — both zero (no OCR, no URL,
///     no dependsOn).
///   * `DecoderConfigDescriptor` (tag `0x04`)
///     * `ObjectTypeIndication` = `0x20` (MPEG-4 Visual / Part 2).
///     * `streamType<<2 | upStream | reserved` =
///       `(0x04<<2) | 0 | 1` = `0x11` (`streamType = 4` is VisualStream).
///     * `bufferSizeDB` (3 bytes BE) = `0`.
///     * `maxBitrate` (4 bytes BE) = `0`.
///     * `avgBitrate` (4 bytes BE) = `0`.
///     * `DecoderSpecificInfo` (tag `0x05`)
///       * VOL bytes (the elementary-stream prefix passed in).
///   * `SLConfigDescriptor` (tag `0x06`)
///     * 1 byte `predefined` = `0x02` (mp4-file SL config — VT accepts it).
///
/// VideoToolbox's MPEG-4 Part 2 decoder picks this up via
/// `kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms`
/// keyed by the four-character atom name `"esds"`.
pub fn build_mpeg4_part_two_esds(vol: &[u8]) -> Vec<u8> {
    // DecoderSpecificInfo (tag 0x05): length = vol.len()
    let mut dsi = Vec::with_capacity(5 + vol.len());
    dsi.push(0x05);
    append_ber_length(&mut dsi, vol.len() as u32);
    dsi.extend_from_slice(vol);

    // DecoderConfigDescriptor (tag 0x04): 13 bytes header + DSI
    let mut dcd = Vec::with_capacity(5 + 13 + dsi.len());
    dcd.push(0x04);
    let dcd_payload_len = 13 + dsi.len() as u32;
    append_ber_length(&mut dcd, dcd_payload_len);
    dcd.push(0x20); // ObjectTypeIndication: MPEG-4 Visual (Part 2)
    dcd.push((0x04 << 2) | 0x01); // streamType=4 (VisualStream), upStream=0, reserved=1
    dcd.extend_from_slice(&[0, 0, 0]); // bufferSizeDB (24-bit)
    dcd.extend_from_slice(&[0, 0, 0, 0]); // maxBitrate
    dcd.extend_from_slice(&[0, 0, 0, 0]); // avgBitrate
    dcd.extend_from_slice(&dsi);

    // SLConfigDescriptor (tag 0x06): 1 byte predefined=2 (mp4 file)
    let mut slc = Vec::with_capacity(6);
    slc.push(0x06);
    append_ber_length(&mut slc, 1);
    slc.push(0x02);

    // ES_Descriptor (tag 0x03): 3-byte header + DCD + SLC
    let mut esd = Vec::with_capacity(5 + 3 + dcd.len() + slc.len());
    esd.push(0x03);
    let esd_payload_len = 3 + dcd.len() as u32 + slc.len() as u32;
    append_ber_length(&mut esd, esd_payload_len);
    esd.extend_from_slice(&[0, 0, 0]); // ES_ID (2 bytes) + flags (1 byte)
    esd.extend_from_slice(&dcd);
    esd.extend_from_slice(&slc);

    // esds FullBox payload: 4 bytes version/flags + ES_Descriptor.
    let mut esds = Vec::with_capacity(4 + esd.len());
    esds.extend_from_slice(&[0, 0, 0, 0]);
    esds.extend_from_slice(&esd);
    esds
}

// ─────────────────────────── AV1 av1C helpers ────────────────────────────────

/// `OBU_SEQUENCE_HEADER` — AV1 spec §6.2.2 obu_type = 1.
pub(crate) const AV1_OBU_SEQUENCE_HEADER: u8 = 1;

/// Read a uleb128-encoded value from `buf[off..]`, returning
/// `(value, bytes_consumed)`. The AV1 low-overhead bitstream format uses
/// uleb128 for `obu_size` (per AV1 spec §4.10.5 / §5.3.1). Returns `None`
/// if the buffer ends mid-value or the encoded value would overflow 32
/// bits (the spec caps obu_size at 32 bits, see §4.10.5).
fn read_uleb128(buf: &[u8], off: usize) -> Option<(u32, usize)> {
    let mut value: u64 = 0;
    let mut shift: u32 = 0;
    let mut i = off;
    // Maximum of 8 continuation bytes (each carrying 7 value bits) covers
    // 56 bits; we additionally bound the final value at u32 because the
    // AV1 spec caps obu_size at 2^32 - 1.
    for _ in 0..8 {
        if i >= buf.len() {
            return None;
        }
        let b = buf[i];
        i += 1;
        value |= ((b & 0x7F) as u64) << shift;
        if value > u32::MAX as u64 {
            return None;
        }
        if (b & 0x80) == 0 {
            return Some((value as u32, i - off));
        }
        shift += 7;
    }
    None
}

/// Locate the first OBU of type `target_obu_type` in `buf` (the bytes of
/// one AV1 low-overhead-bitstream temporal unit, per spec §5.2). Returns
/// the slice covering the full OBU (header byte(s) + uleb128 size field +
/// payload), or `None` if no matching OBU is found or the buffer is
/// malformed.
///
/// AV1's low-overhead bitstream format (the shape produced by IVF /
/// Matroska / MP4 demuxers, per the AV1 ISOBMFF binding spec §2.4) sets
/// `obu_has_size_field = 1` on every OBU. The OBU layout per spec §5.3.2
/// is therefore: 1-byte header, optional 1-byte extension header (when
/// `obu_extension_flag = 1`), uleb128 `obu_size`, then `obu_size` payload
/// bytes.
fn find_av1_obu(buf: &[u8], target_obu_type: u8) -> Option<&[u8]> {
    let mut i = 0usize;
    while i < buf.len() {
        let header = buf[i];
        // obu_forbidden_bit must be 0 (AV1 spec §6.2.2). If not, the buffer
        // is not a valid OBU stream — bail out.
        if (header & 0x80) != 0 {
            return None;
        }
        let obu_type = (header >> 3) & 0x0F;
        let extension_flag = (header & 0x04) != 0;
        let has_size_field = (header & 0x02) != 0;
        // Low-overhead bitstream requires has_size_field = 1 (spec §5.2).
        // Without it we can't walk the buffer safely; the round-8 path
        // (no extension atom) takes over.
        if !has_size_field {
            return None;
        }
        let mut cursor = i + 1;
        if extension_flag {
            if cursor >= buf.len() {
                return None;
            }
            cursor += 1;
        }
        let (obu_size, consumed) = read_uleb128(buf, cursor)?;
        cursor += consumed;
        let payload_end = cursor.checked_add(obu_size as usize)?;
        if payload_end > buf.len() {
            return None;
        }
        if obu_type == target_obu_type {
            return Some(&buf[i..payload_end]);
        }
        i = payload_end;
    }
    None
}

/// Extract the AV1 Sequence Header OBU (full bytes including the 1-or-2
/// byte header, uleb128 size field, and payload) from `buf`, which is the
/// bytes of an AV1 low-overhead-bitstream temporal unit.
///
/// Returns the OBU slice exactly as it appears in the input — suitable for
/// inclusion verbatim in the `configOBUs` field of an
/// `AV1CodecConfigurationRecord` (see AV1 ISOBMFF binding spec §2.3.4,
/// which states `configOBUs SHALL contain at most one Sequence Header OBU
/// and if present, it SHALL be the first OBU`).
///
/// Returns `None` if no Sequence Header OBU is present in `buf`, or if the
/// OBU framing is invalid (forbidden-bit set, `obu_has_size_field = 0`,
/// truncated uleb128, payload exceeds buffer).
pub fn extract_av1_sequence_header_obu(buf: &[u8]) -> Option<&[u8]> {
    find_av1_obu(buf, AV1_OBU_SEQUENCE_HEADER)
}

/// Parsed subset of the AV1 Sequence Header OBU fields needed for
/// `AV1CodecConfigurationRecord` (per AV1 ISOBMFF binding spec §2.3.4).
///
/// The Sequence Header OBU bit syntax is laid out in AV1 spec §5.5.1
/// (general sequence header) + §5.5.2 (color config). This struct holds
/// only the fields the av1C record requires; the rest of the sequence
/// header travels along verbatim inside `configOBUs`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
#[doc(hidden)]
pub struct Av1SeqHeaderFields {
    pub seq_profile: u8,
    pub seq_level_idx_0: u8,
    pub seq_tier_0: u8,
    pub high_bitdepth: u8,
    pub twelve_bit: u8,
    pub monochrome: u8,
    pub chroma_subsampling_x: u8,
    pub chroma_subsampling_y: u8,
    pub chroma_sample_position: u8,
}

impl From<&oxideav_bitstream::av1::Av1SequenceHeader> for Av1SeqHeaderFields {
    fn from(s: &oxideav_bitstream::av1::Av1SequenceHeader) -> Self {
        let c = &s.color_config;
        Av1SeqHeaderFields {
            seq_profile: s.seq_profile,
            seq_level_idx_0: s.seq_level_idx_0,
            seq_tier_0: s.seq_tier_0.into(),
            high_bitdepth: (c.bit_depth > 8).into(),
            twelve_bit: (c.bit_depth == 12).into(),
            monochrome: c.monochrome.into(),
            chroma_subsampling_x: c.subsampling_x.into(),
            chroma_subsampling_y: c.subsampling_y.into(),
            chroma_sample_position: c.chroma_sample_position,
        }
    }
}

impl Av1SeqHeaderFields {
    /// Conservative defaults used when the Sequence Header OBU payload
    /// can't be fully parsed: 8-bit 4:2:0 main-profile colour layout. The
    /// `configOBUs` field still carries the Sequence Header verbatim so a
    /// fully-spec-compliant consumer re-derives the precise values.
    pub fn defaults() -> Self {
        Self {
            seq_profile: 0,
            seq_level_idx_0: 0,
            seq_tier_0: 0,
            high_bitdepth: 0,
            twelve_bit: 0,
            monochrome: 0,
            chroma_subsampling_x: 1,
            chroma_subsampling_y: 1,
            chroma_sample_position: 0,
        }
    }
}

/// Strict MSB-first bit reader over a byte slice. Returns `None` on
/// exhaustion. Used only to walk the Sequence Header OBU payload to
/// recover the fields needed for `AV1CodecConfigurationRecord` —
/// arithmetic coding and entropy stuff are out of scope here.
struct BitReader<'a> {
    buf: &'a [u8],
    bit_pos: usize,
}

impl<'a> BitReader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf, bit_pos: 0 }
    }

    fn read(&mut self, n: u32) -> Option<u32> {
        let mut v = 0u32;
        for _ in 0..n {
            let byte_idx = self.bit_pos >> 3;
            if byte_idx >= self.buf.len() {
                return None;
            }
            let bit_idx = 7 - (self.bit_pos & 7);
            let b = (self.buf[byte_idx] >> bit_idx) & 1;
            v = (v << 1) | b as u32;
            self.bit_pos += 1;
        }
        Some(v)
    }
}

/// Parse the subset of Sequence Header OBU fields needed for the av1C
/// record (per AV1 spec §5.5.1 + §5.5.2). `payload` is the OBU payload
/// (the bytes after the OBU header and uleb128 size field).
///
/// Returns `Av1SeqHeaderFields::defaults()` if the payload is too short to
/// reach a field — av1C will still be built with the Sequence Header OBU
/// in `configOBUs`, which is the authoritative source per the binding
/// spec §2.3.4.
#[doc(hidden)]
pub fn parse_av1_seq_header_fields(payload: &[u8]) -> Av1SeqHeaderFields {
    let mut out = Av1SeqHeaderFields::defaults();
    let mut br = BitReader::new(payload);

    let Some(sp) = br.read(3) else {
        return out;
    };
    out.seq_profile = sp as u8;
    let Some(_still_picture) = br.read(1) else {
        return out;
    };
    let Some(reduced) = br.read(1) else {
        return out;
    };

    if reduced == 1 {
        // reduced_still_picture_header path: only seq_level_idx[0] is
        // signalled; seq_tier[0] = 0 by definition (spec §5.5.1).
        let Some(lvl) = br.read(5) else { return out };
        out.seq_level_idx_0 = lvl as u8;
        out.seq_tier_0 = 0;
    } else {
        // Full path: skip the optional timing/decoder-model and operating-
        // point structures we don't need. We only need operating point 0.
        let Some(timing_present) = br.read(1) else {
            return out;
        };
        let mut decoder_model_present = 0u32;
        if timing_present == 1 {
            // timing_info(): num_units_in_display_tick u(32) +
            // time_scale u(32) + equal_picture_interval u(1); if set, then
            // uvlc num_ticks_per_picture_minus_1. We don't read uvlc so
            // bail to defaults if it's set (rare for live VT input).
            let Some(_num_units) = br.read(32) else {
                return out;
            };
            let Some(_time_scale) = br.read(32) else {
                return out;
            };
            let Some(equal_pic) = br.read(1) else {
                return out;
            };
            if equal_pic == 1 {
                // uvlc encoding — give up and rely on configOBUs verbatim.
                return out;
            }
            let Some(dmp) = br.read(1) else { return out };
            decoder_model_present = dmp;
            if decoder_model_present == 1 {
                // decoder_model_info(): 5 + 32 + 10 + 5 = 52 bits. Skip.
                if br.read(52).is_none() {
                    return out;
                }
            }
        }
        let Some(initial_display_present) = br.read(1) else {
            return out;
        };
        let Some(op_cnt_minus_1) = br.read(5) else {
            return out;
        };

        for i in 0..=op_cnt_minus_1 {
            // operating_point_idc[i] u(12)
            let Some(_op_idc) = br.read(12) else {
                return out;
            };
            let Some(lvl) = br.read(5) else { return out };
            let mut tier = 0u32;
            if lvl > 7 {
                let Some(t) = br.read(1) else { return out };
                tier = t;
            }
            if i == 0 {
                out.seq_level_idx_0 = lvl as u8;
                out.seq_tier_0 = tier as u8;
            }
            if decoder_model_present == 1 {
                let Some(dm_for_op) = br.read(1) else {
                    return out;
                };
                if dm_for_op == 1 {
                    // operating_parameters_info(i): 2 * (bitrate_minus_1
                    // uvlc) + buffer_size_minus_1 uvlc + ...; we don't
                    // walk uvlc — give up.
                    return out;
                }
            }
            if initial_display_present == 1 {
                let Some(idp_for_op) = br.read(1) else {
                    return out;
                };
                if idp_for_op == 1 {
                    let Some(_idd_minus_1) = br.read(4) else {
                        return out;
                    };
                }
            }
        }
    }

    // Skip to color_config: walk past frame size / id / superblock /
    // filter-intra / intra-edge-filter / [non-reduced flags] / superres /
    // cdef / restoration. We only need the bits up to and including
    // color_config; if any read fails we fall back to defaults.
    let Some(fwb) = br.read(4) else { return out };
    let Some(fhb) = br.read(4) else { return out };
    let n_w = fwb + 1;
    let n_h = fhb + 1;
    if br.read(n_w).is_none() {
        return out;
    }
    if br.read(n_h).is_none() {
        return out;
    }

    let mut frame_id_present = 0u32;
    if reduced == 0 {
        let Some(fid) = br.read(1) else { return out };
        frame_id_present = fid;
    }
    if frame_id_present == 1 {
        if br.read(4).is_none() {
            return out;
        }
        if br.read(3).is_none() {
            return out;
        }
    }
    // use_128x128_superblock, enable_filter_intra, enable_intra_edge_filter.
    if br.read(3).is_none() {
        return out;
    }
    if reduced == 0 {
        // enable_interintra_compound, enable_masked_compound,
        // enable_warped_motion, enable_dual_filter, enable_order_hint.
        let Some(flags5) = br.read(5) else { return out };
        let enable_order_hint = flags5 & 1;
        if enable_order_hint == 1 {
            // enable_jnt_comp + enable_ref_frame_mvs.
            if br.read(2).is_none() {
                return out;
            }
        }
        let Some(seq_choose_sct) = br.read(1) else {
            return out;
        };
        let mut seq_force_sct = 2u32; // SELECT_SCREEN_CONTENT_TOOLS = 2.
        if seq_choose_sct == 0 {
            let Some(s) = br.read(1) else { return out };
            seq_force_sct = s;
        }
        if seq_force_sct > 0 {
            let Some(seq_choose_imv) = br.read(1) else {
                return out;
            };
            if seq_choose_imv == 0 && br.read(1).is_none() {
                return out;
            }
        }
        if enable_order_hint == 1 && br.read(3).is_none() {
            return out;
        }
    }
    // enable_superres, enable_cdef, enable_restoration.
    if br.read(3).is_none() {
        return out;
    }

    // color_config (spec §5.5.2).
    let Some(hbd) = br.read(1) else { return out };
    out.high_bitdepth = hbd as u8;
    if out.seq_profile == 2 && out.high_bitdepth == 1 {
        let Some(tb) = br.read(1) else { return out };
        out.twelve_bit = tb as u8;
    }
    if out.seq_profile == 1 {
        out.monochrome = 0;
    } else {
        let Some(mc) = br.read(1) else { return out };
        out.monochrome = mc as u8;
    }
    let Some(cdp) = br.read(1) else { return out };
    if cdp == 1 {
        // color_primaries(8) + transfer_characteristics(8) +
        // matrix_coefficients(8).
        if br.read(24).is_none() {
            return out;
        }
    }
    if out.monochrome == 1 {
        if br.read(1).is_none() {
            // color_range
            return out;
        }
        out.chroma_subsampling_x = 1;
        out.chroma_subsampling_y = 1;
        out.chroma_sample_position = 0;
        return out;
    }
    // color_range path: subsampling depends on seq_profile + BitDepth.
    if br.read(1).is_none() {
        return out;
    }
    let bit_depth = if out.seq_profile == 2 && out.high_bitdepth == 1 {
        if out.twelve_bit == 1 { 12 } else { 10 }
    } else if out.high_bitdepth == 1 {
        10
    } else {
        8
    };
    if out.seq_profile == 0 {
        out.chroma_subsampling_x = 1;
        out.chroma_subsampling_y = 1;
    } else if out.seq_profile == 1 {
        out.chroma_subsampling_x = 0;
        out.chroma_subsampling_y = 0;
    } else if bit_depth == 12 {
        let Some(sx) = br.read(1) else { return out };
        out.chroma_subsampling_x = sx as u8;
        if out.chroma_subsampling_x == 1 {
            let Some(sy) = br.read(1) else { return out };
            out.chroma_subsampling_y = sy as u8;
        } else {
            out.chroma_subsampling_y = 0;
        }
    } else {
        out.chroma_subsampling_x = 1;
        out.chroma_subsampling_y = 0;
    }
    if out.chroma_subsampling_x == 1
        && out.chroma_subsampling_y == 1
        && let Some(csp) = br.read(2)
    {
        out.chroma_sample_position = csp as u8;
    }
    out
}

/// Build an `AV1CodecConfigurationRecord` from a Sequence Header OBU,
/// per the AV1 ISOBMFF binding spec §2.3.3.
///
/// The byte layout (all big-endian, bit-packed from the MSB):
///
/// * Byte 0: `marker(1) = 1`, `version(7) = 1` → `0x81`.
/// * Byte 1: `seq_profile(3)`, `seq_level_idx_0(5)`.
/// * Byte 2: `seq_tier_0(1)`, `high_bitdepth(1)`, `twelve_bit(1)`,
///   `monochrome(1)`, `chroma_subsampling_x(1)`,
///   `chroma_subsampling_y(1)`, `chroma_sample_position(2)`.
/// * Byte 3: `reserved(3) = 0`, `initial_presentation_delay_present(1) = 0`,
///   `reserved(4) = 0`.
/// * Bytes 4..: `configOBUs[]` — the Sequence Header OBU verbatim.
///
/// We always set `initial_presentation_delay_present = 0` because our
/// extension-atom path produces a record valid for the entire decode
/// stream and the spec leaves the `initial_display_delay_minus_1[0]`
/// signalling inside the Sequence Header OBU.
///
/// VideoToolbox picks this record up via
/// `kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms` keyed
/// by the four-character atom name `"av1C"`.
pub fn build_av1c_config_record(sequence_header_obu: &[u8]) -> Vec<u8> {
    // Try to extract the Sequence Header payload — i.e. strip the OBU
    // header + uleb128 size field — so we can pull the seq_profile /
    // level / tier / colour-config fields per the binding spec. If
    // anything looks malformed we fall back to the defaults; the
    // configOBUs field always carries the OBU verbatim so consumers can
    // re-derive everything.
    let fields = sequence_header_payload(sequence_header_obu)
        .map(
            |payload| match oxideav_bitstream::av1::parse_sequence_header(payload) {
                Ok(s) => Av1SeqHeaderFields::from(&s),
                // Outside the shared parser's envelope (several
                // operating points): the local walk gets what it can.
                Err(_) => parse_av1_seq_header_fields(payload),
            },
        )
        .unwrap_or_else(Av1SeqHeaderFields::defaults);

    let mut out = Vec::with_capacity(4 + sequence_header_obu.len());
    // Byte 0: marker = 1 in bit 7, version = 1 in bits 6..0.
    out.push(0x81);
    // Byte 1: seq_profile in bits 7..5, seq_level_idx_0 in bits 4..0.
    out.push(((fields.seq_profile & 0x07) << 5) | (fields.seq_level_idx_0 & 0x1F));
    // Byte 2: seq_tier_0 bit 7, high_bitdepth bit 6, twelve_bit bit 5,
    // monochrome bit 4, chroma_subsampling_x bit 3,
    // chroma_subsampling_y bit 2, chroma_sample_position bits 1..0.
    let mut b2 = 0u8;
    b2 |= (fields.seq_tier_0 & 1) << 7;
    b2 |= (fields.high_bitdepth & 1) << 6;
    b2 |= (fields.twelve_bit & 1) << 5;
    b2 |= (fields.monochrome & 1) << 4;
    b2 |= (fields.chroma_subsampling_x & 1) << 3;
    b2 |= (fields.chroma_subsampling_y & 1) << 2;
    b2 |= fields.chroma_sample_position & 0x03;
    out.push(b2);
    // Byte 3: reserved(3)=0, initial_presentation_delay_present(1)=0,
    // reserved(4)=0.
    out.push(0);
    // configOBUs: Sequence Header OBU verbatim.
    out.extend_from_slice(sequence_header_obu);
    out
}

/// Strip the OBU header + uleb128 size field off a Sequence Header OBU,
/// returning the payload slice. Mirrors `find_av1_obu`'s framing.
fn sequence_header_payload(obu: &[u8]) -> Option<&[u8]> {
    if obu.is_empty() {
        return None;
    }
    let header = obu[0];
    if (header & 0x80) != 0 {
        return None;
    }
    let extension_flag = (header & 0x04) != 0;
    let has_size_field = (header & 0x02) != 0;
    if !has_size_field {
        return None;
    }
    let mut cursor = 1usize;
    if extension_flag {
        if cursor >= obu.len() {
            return None;
        }
        cursor += 1;
    }
    let (obu_size, consumed) = read_uleb128(obu, cursor)?;
    cursor += consumed;
    let end = cursor.checked_add(obu_size as usize)?;
    if end > obu.len() {
        return None;
    }
    Some(&obu[cursor..end])
}

// ─────────────────────────── VVC (H.266) helpers ─────────────────────────────
//
// All VVC byte-stream / NAL-unit-type / configuration-record layout below is
// derived from:
//
// * Rec. ITU-T H.266 (V4) (01/2026) — `docs/video/h266/T-REC-H.266-202601-I.pdf`.
//   - §7.3.1.2 NAL unit header (2 bytes: `forbidden_zero_bit(1)` +
//     `nuh_reserved_zero_bit(1)` + `nuh_layer_id(6)` + `nal_unit_type(5)` +
//     `nuh_temporal_id_plus1(3)`).
//   - Table 5 — NAL unit type codes (TRAIL_NUT = 0, IDR_W_RADL = 7,
//     IDR_N_LP = 8, CRA_NUT = 9, GDR_NUT = 10, OPI_NUT = 12, DCI_NUT = 13,
//     VPS_NUT = 14, SPS_NUT = 15, PPS_NUT = 16, PREFIX_APS_NUT = 17,
//     SUFFIX_APS_NUT = 18, PH_NUT = 19, AUD_NUT = 20, …).
//   - Annex B — byte stream format: each NAL unit is preceded by a 3-byte
//     start code prefix `0x00 0x00 0x01`, optionally preceded by one or
//     more leading/trailing/zero-bytes (so 4-byte `0x00 0x00 0x00 0x01`
//     also marks a NAL boundary).
//
// * ISO/IEC 14496-15:2024 §11.2.4.2 — `VvcDecoderConfigurationRecord`:
//   `docs/container/isobmff/ISO_IEC_14496-15-2024.pdf`. The minimal record
//   we build sets `ptl_present_flag = 0` (PTL re-extracted by the decoder
//   from the SPS) and arrays it in the recommended order DCI, OPI, VPS,
//   SPS, PPS, PREFIX_APS, with `LengthSizeMinusOne = 3` (4-byte length
//   prefix) so VT picks up the NAL units via length-prefix framing inside
//   the format-description extension atom.

/// Selected `nal_unit_type` codes from H.266 Table 5 used by the
/// access-unit splitter and the vvcC configuration-record builder. Each
/// constant matches the 5-bit value found in bits 7..3 of the second NAL
/// header byte (i.e. `(byte1 >> 3) & 0x1F`).
pub const VVC_NUT_TRAIL: u8 = 0;
pub const VVC_NUT_STSA: u8 = 1;
pub const VVC_NUT_RADL: u8 = 2;
pub const VVC_NUT_RASL: u8 = 3;
pub const VVC_NUT_IDR_W_RADL: u8 = 7;
pub const VVC_NUT_IDR_N_LP: u8 = 8;
pub const VVC_NUT_CRA: u8 = 9;
pub const VVC_NUT_GDR: u8 = 10;
pub const VVC_NUT_OPI: u8 = 12;
pub const VVC_NUT_DCI: u8 = 13;
pub const VVC_NUT_VPS: u8 = 14;
pub const VVC_NUT_SPS: u8 = 15;
pub const VVC_NUT_PPS: u8 = 16;
pub const VVC_NUT_PREFIX_APS: u8 = 17;
pub const VVC_NUT_SUFFIX_APS: u8 = 18;
pub const VVC_NUT_PH: u8 = 19;
pub const VVC_NUT_AUD: u8 = 20;
pub const VVC_NUT_EOS: u8 = 21;
pub const VVC_NUT_EOB: u8 = 22;
pub const VVC_NUT_PREFIX_SEI: u8 = 23;
pub const VVC_NUT_SUFFIX_SEI: u8 = 24;
pub const VVC_NUT_FD: u8 = 25;

/// Return `true` for a VCL NAL unit type (0..11, the slice-carrying types
/// per H.266 Table 5). Used to distinguish VCL boundaries from parameter
/// set boundaries when carving access units.
pub fn vvc_is_vcl_nut(nut: u8) -> bool {
    nut <= 11
}

/// Decode the 5-bit `nal_unit_type` from a 2-byte VVC NAL unit header.
/// Returns `None` if `header` is shorter than 2 bytes or if the byte 0
/// `forbidden_zero_bit` / `nuh_reserved_zero_bit` are set (both must be 0
/// per H.266 §7.4.2.2 — non-zero indicates non-VVC data or a corrupted
/// stream).
pub fn vvc_nal_unit_type(header: &[u8]) -> Option<u8> {
    if header.len() < 2 {
        return None;
    }
    // Byte 0 layout: forbidden_zero_bit(1) | nuh_reserved_zero_bit(1) |
    // nuh_layer_id(6). The two top bits must both be 0.
    if (header[0] & 0xC0) != 0 {
        return None;
    }
    // Byte 1 layout: nal_unit_type(5) | nuh_temporal_id_plus1(3).
    Some((header[1] >> 3) & 0x1F)
}

/// Walk a VVC Annex-B byte stream and return a vector of `(offset, length)`
/// pairs where each entry covers a single NAL unit's bytes — *not*
/// including the preceding start code prefix.
///
/// Start codes per H.266 Annex B are `0x00 0x00 0x01` (3 bytes) optionally
/// preceded by a `zero_byte = 0x00` (the 4-byte form `0x00 0x00 0x00 0x01`).
/// The walker recognises both forms. Bytes between NAL units that aren't
/// part of a start code (rare leading/trailing zero bytes) are dropped.
///
/// Returns an empty vector for an empty input or for input that contains no
/// start codes at all.
pub fn split_vvc_nal_units(buf: &[u8]) -> Vec<(usize, usize)> {
    let mut nal_starts: Vec<usize> = Vec::new();
    let mut i = 0usize;
    while i + 3 <= buf.len() {
        if buf[i] == 0 && buf[i + 1] == 0 && buf[i + 2] == 1 {
            nal_starts.push(i + 3);
            i += 3;
        } else {
            i += 1;
        }
    }
    let mut out: Vec<(usize, usize)> = Vec::with_capacity(nal_starts.len());
    for (idx, &start) in nal_starts.iter().enumerate() {
        let mut end = nal_starts.get(idx + 1).copied().unwrap_or(buf.len());
        // The next NAL's start-code prefix can be either 3 or 4 bytes; back
        // up `end` past any preceding `zero_byte` (and past the start code
        // prefix itself, which is `start - 3` for the next NAL).
        if let Some(&next_start) = nal_starts.get(idx + 1) {
            // next_start points to the byte AFTER the start code prefix, so
            // the prefix occupies bytes `next_start - 3 .. next_start`. The
            // optional preceding zero_byte sits at `next_start - 4` if the
            // 4-byte form is in use.
            end = next_start.saturating_sub(3);
            if end > start && buf[end - 1] == 0 {
                end -= 1;
            }
        }
        if end > start {
            out.push((start, end - start));
        }
    }
    out
}

/// Extract every NAL unit of a given `nal_unit_type` from a VVC Annex-B
/// byte stream. Each returned slice covers the NAL unit's bytes (header +
/// RBSP) with no start code prefix. Useful for harvesting VPS / SPS / PPS
/// to populate a `VvcDecoderConfigurationRecord` array.
pub fn extract_vvc_nals_of_type(buf: &[u8], nut: u8) -> Vec<&[u8]> {
    let mut out: Vec<&[u8]> = Vec::new();
    for (off, len) in split_vvc_nal_units(buf) {
        let nal = &buf[off..off + len];
        if let Some(t) = vvc_nal_unit_type(nal)
            && t == nut
        {
            out.push(nal);
        }
    }
    out
}

/// Extract the VVC configuration prefix — the leading non-VCL NAL units
/// (DCI, OPI, VPS, SPS, PPS, prefix APS) — from a VVC Annex-B byte stream,
/// stopping at the first VCL NAL unit boundary.
///
/// Returns the slice of `buf` from offset 0 up to (but not including) the
/// start code prefix of the first VCL NAL unit. Returns `None` if `buf`
/// starts with a VCL NAL unit (no configuration to extract) or contains
/// no NAL units at all.
///
/// The slice is suitable as the bitstream prefix that would be supplied to
/// `build_vvc_decoder_config_record` after this function pulls the parameter
/// sets via `extract_vvc_nals_of_type`.
pub fn extract_vvc_config_prefix(buf: &[u8]) -> Option<&[u8]> {
    // Walk the start codes; for each one inspect the NAL unit type and stop
    // when we see a VCL boundary. Return `Some` of the slice from offset 0
    // up to the start of the start code prefix of the first VCL NAL.
    let mut i = 0usize;
    while i + 3 <= buf.len() {
        if buf[i] == 0 && buf[i + 1] == 0 && buf[i + 2] == 1 {
            // Start code at [i..i+3]; NAL starts at i+3. Check VCL.
            let nal_off = i + 3;
            if nal_off + 2 <= buf.len()
                && let Some(nut) = vvc_nal_unit_type(&buf[nal_off..nal_off + 2])
                && vvc_is_vcl_nut(nut)
            {
                // Back up past an optional preceding zero_byte (the
                // 4-byte start code form `00 00 00 01`).
                let mut prefix_end = i;
                if prefix_end > 0 && buf[prefix_end - 1] == 0 {
                    prefix_end -= 1;
                }
                return if prefix_end == 0 {
                    None
                } else {
                    Some(&buf[..prefix_end])
                };
            }
            i += 3;
        } else {
            i += 1;
        }
    }
    None
}

/// Build an array entry for a `VvcDecoderConfigurationRecord`:
/// `array_completeness(1) | reserved(2)=0 | NAL_unit_type(5)` byte,
/// followed by (when `nut` is neither DCI_NUT nor OPI_NUT) a `u16` count of
/// NAL units, then for each NAL unit a `u16 nal_unit_length` and the NAL
/// unit bytes themselves.
///
/// `array_completeness` is set to `0` (NAL units of the indicated type
/// could also appear in samples) since we don't enforce in-band/out-of-band
/// exclusivity in this round.
fn build_vvc_array(nut: u8, nals: &[&[u8]]) -> Vec<u8> {
    let mut out: Vec<u8> = Vec::new();
    // First byte: array_completeness(1) | reserved(2)=0 | NAL_unit_type(5).
    out.push(nut & 0x1F);
    if nut != VVC_NUT_DCI && nut != VVC_NUT_OPI {
        let count = nals.len().min(u16::MAX as usize) as u16;
        out.extend_from_slice(&count.to_be_bytes());
    }
    for nal in nals {
        let len = nal.len().min(u16::MAX as usize) as u16;
        out.extend_from_slice(&len.to_be_bytes());
        out.extend_from_slice(&nal[..len as usize]);
    }
    out
}

/// Build a minimal `VvcDecoderConfigurationRecord` (vvcC payload, per
/// ISO/IEC 14496-15 §11.2.4.2.2) from the parameter-set NAL units found in
/// `prefix` (a VVC Annex-B byte stream).
///
/// Layout (`ptl_present_flag = 0` form, which lets VT re-extract PTL from
/// the SPS):
///
/// * Byte 0: `reserved(5) = 0b11111` | `LengthSizeMinusOne(2) = 3` |
///   `ptl_present_flag(1) = 0` → `0b11111110` = `0xFE`. The
///   `LengthSizeMinusOne = 3` selects the standard 4-byte length prefix for
///   the NAL units VT will see in the bitstream payload going through
///   `submit_frame`.
/// * Byte 1: `num_of_arrays`.
/// * Bytes 2..: array entries in the order recommended by the spec —
///   DCI, OPI, VPS, SPS, PPS, prefix APS.
///
/// Arrays that have no NAL units in `prefix` are omitted (so a stream with
/// only VPS+SPS+PPS produces a 3-array record).
///
/// VideoToolbox picks this record up via
/// `kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms` keyed by
/// the four-character atom name `"vvcC"`.
pub fn build_vvc_decoder_config_record(prefix: &[u8]) -> Vec<u8> {
    // Harvest each parameter-set NAL unit type the spec's array order
    // recommends. Each list's elements are slices into `prefix` (no start
    // codes, just the NAL bytes themselves).
    let dci = extract_vvc_nals_of_type(prefix, VVC_NUT_DCI);
    let opi = extract_vvc_nals_of_type(prefix, VVC_NUT_OPI);
    let vps = extract_vvc_nals_of_type(prefix, VVC_NUT_VPS);
    let sps = extract_vvc_nals_of_type(prefix, VVC_NUT_SPS);
    let pps = extract_vvc_nals_of_type(prefix, VVC_NUT_PPS);
    let prefix_aps = extract_vvc_nals_of_type(prefix, VVC_NUT_PREFIX_APS);

    // Build each array body (skipping empty arrays).
    let arrays: Vec<(u8, &[&[u8]])> = [
        (VVC_NUT_DCI, dci.as_slice()),
        (VVC_NUT_OPI, opi.as_slice()),
        (VVC_NUT_VPS, vps.as_slice()),
        (VVC_NUT_SPS, sps.as_slice()),
        (VVC_NUT_PPS, pps.as_slice()),
        (VVC_NUT_PREFIX_APS, prefix_aps.as_slice()),
    ]
    .into_iter()
    .filter(|(_, n)| !n.is_empty())
    .collect();

    let num_of_arrays = arrays.len().min(u8::MAX as usize) as u8;

    let mut out: Vec<u8> = Vec::new();
    // Byte 0: reserved(5)=0b11111 | LengthSizeMinusOne(2)=3 | ptl_present(1)=0.
    out.push(0b1111_1110);
    // Byte 1: num_of_arrays.
    out.push(num_of_arrays);
    for (nut, nals) in arrays {
        out.extend_from_slice(&build_vvc_array(nut, nals));
    }
    out
}

/// Split a VVC Annex-B elementary-stream buffer into per-access-unit
/// payloads.
///
/// H.266 §7.4.2.4 specifies that an access unit (AU) begins at an AUD NAL
/// unit when one is present, or otherwise at the first VCL NAL unit of a
/// new picture (signalled by the picture header `PH_NUT` immediately
/// preceding the first VCL slice, or by a slice-header context change for
/// streams that omit PH_NUT). For VT submission, splitting on either of:
///
///   * an `AUD_NUT` (= 20), or
///   * a `PH_NUT` (= 19), or
///   * a transition from non-VCL to VCL when no PH_NUT has been seen in the
///     current pending unit
///
/// yields per-picture access units valid as VT `CMSampleBuffer` payloads.
/// All leading parameter-set NAL units (DCI / OPI / VPS / SPS / PPS /
/// PREFIX_APS) preceding the first VCL boundary are attached to the first
/// access unit so the VOL / sequence configuration travels with it.
///
/// If no start codes are present in `buf`, the buffer is returned as a
/// single access unit (defensive: shouldn't happen for a valid VVC
/// elementary stream).
pub fn split_vvc_access_units(buf: &[u8]) -> Vec<&[u8]> {
    // Collect (start_code_prefix_start, nal_unit_type) for every NAL.
    // start_code_prefix_start is the byte index of the first `0x00` of the
    // start code prefix (3- or 4-byte form), so slicing
    // `buf[prefix_start..next_prefix_start]` produces a slice whose first
    // bytes are the start code prefix itself — exactly what VT wants.
    let mut nal_info: Vec<(usize, u8)> = Vec::new();
    let mut i = 0usize;
    while i + 3 <= buf.len() {
        if buf[i] == 0 && buf[i + 1] == 0 && buf[i + 2] == 1 {
            let nal_off = i + 3;
            // Determine the prefix start (back up one if preceded by 0x00).
            let prefix_start = if i > 0 && buf[i - 1] == 0 { i - 1 } else { i };
            // Decode nal_unit_type from the 2-byte header that follows the
            // start code prefix.
            let nut = if nal_off + 2 <= buf.len() {
                vvc_nal_unit_type(&buf[nal_off..nal_off + 2]).unwrap_or(0xFF)
            } else {
                0xFF
            };
            nal_info.push((prefix_start, nut));
            i = nal_off; // continue scanning from the byte after start code
        } else {
            i += 1;
        }
    }

    if nal_info.is_empty() {
        return if buf.is_empty() {
            Vec::new()
        } else {
            vec![buf]
        };
    }

    // Determine the offset at which each access unit begins. AU 0 starts
    // at offset 0 and absorbs every leading non-VCL NAL plus the first
    // picture header (PH_NUT) / AUD and the first VCL. Subsequent AU
    // boundaries fire at the next *occurrence* of:
    //   - an AUD_NUT,
    //   - a PH_NUT, or
    //   - a VCL NAL when no PH_NUT was seen since the last boundary.
    //
    // The "saw_*" flags track state since the most recent boundary; the
    // first PH/AUD does not re-open AU 0, it merely arms the state so that
    // the *next* PH/AUD/VCL-after-VCL fires.
    let mut au_starts: Vec<usize> = vec![0];
    let mut saw_vcl_in_current = false;
    let mut saw_ph_in_current = false;
    let mut saw_aud_in_current = false;
    for (idx, &(prefix_start, nut)) in nal_info.iter().enumerate() {
        if idx == 0 {
            // AU 0 always starts at NAL 0 — record the boundary's flags
            // based on its type so a same-type NAL later opens AU 1.
            match nut {
                VVC_NUT_PH => saw_ph_in_current = true,
                VVC_NUT_AUD => saw_aud_in_current = true,
                t if vvc_is_vcl_nut(t) => saw_vcl_in_current = true,
                _ => {}
            }
            continue;
        }
        let start_new = match nut {
            VVC_NUT_AUD if saw_aud_in_current || saw_vcl_in_current || saw_ph_in_current => true,
            VVC_NUT_PH if saw_ph_in_current || saw_vcl_in_current => true,
            t if vvc_is_vcl_nut(t) && !saw_ph_in_current && saw_vcl_in_current => true,
            _ => false,
        };
        if start_new {
            au_starts.push(prefix_start);
            saw_vcl_in_current = false;
            saw_ph_in_current = false;
            saw_aud_in_current = false;
        }
        match nut {
            VVC_NUT_PH => saw_ph_in_current = true,
            VVC_NUT_AUD => saw_aud_in_current = true,
            t if vvc_is_vcl_nut(t) => saw_vcl_in_current = true,
            _ => {}
        }
    }

    // AU 0's prefix_start is always 0 (so the leading parameter sets ride
    // with the first picture). For each AU, the next AU's prefix_start
    // bounds the slice end; for the final AU, the end is buf.len().
    let mut out: Vec<&[u8]> = Vec::with_capacity(au_starts.len());
    for (idx, &start) in au_starts.iter().enumerate() {
        let begin = if idx == 0 { 0 } else { start };
        let end = au_starts.get(idx + 1).copied().unwrap_or(buf.len());
        if end > begin {
            out.push(&buf[begin..end]);
        }
    }
    out
}

// ─────────────────────────── Coded-size probes ───────────────────────────────

/// A session configuration called for by an access unit (see
/// `BlobDecoder::coded_config`).
struct CodedConfig {
    size: (usize, usize),
    atom: Option<(&'static str, Vec<u8>)>,
    /// Sample layout and colour signal, for the codecs whose header
    /// states them.
    layout: Option<PixelFormat>,
    color: ColorSignal,
}

impl CodedConfig {
    fn sized(size: (usize, usize)) -> Self {
        CodedConfig {
            size,
            atom: None,
            layout: None,
            color: ColorSignal::unspecified(),
        }
    }
}

/// Picture size (`X` × `Y`, T.81 §B.2.2) of the first DCT-process SOF
/// segment of a JPEG image, `None` without one (or with `Y = 0`, a
/// height defined later by DNL).
pub fn jpeg_sof_size(data: &[u8]) -> Option<(usize, usize)> {
    let seg = jpeg_sof_segment(data)?;
    if seg.len() < 5 {
        return None;
    }
    let y = u16::from_be_bytes([seg[1], seg[2]]) as usize;
    let x = u16::from_be_bytes([seg[3], seg[4]]) as usize;
    (x > 0 && y > 0).then_some((x, y))
}

/// Uncompressed header of a VP9 key frame (§6.2, read with
/// `oxideav-bitstream`); the first frame of a superframe (Annex B) is
/// the one inspected. `None` for inter / intra-only / show-existing
/// frames.
fn vp9_key_frame_header(chunk: &[u8]) -> Option<oxideav_bitstream::vp9::Vp9UncompressedHeader> {
    let frame = *oxideav_bitstream::vp9::frame::split_superframe(chunk).first()?;
    let h = oxideav_bitstream::vp9::parse_uncompressed_header(frame).ok()?;
    (h.frame_type == 0 && !h.show_existing_frame).then_some(h)
}

/// The `vpcC` configuration record for the key frame leading `chunk`,
/// or `None` when the chunk does not start with a key frame or its
/// sampling has no code in the record.
fn vp9_config_record_for(chunk: &[u8]) -> Option<Vec<u8>> {
    let h = vp9_key_frame_header(chunk)?;
    build_vp9_config_record(&Vp9ConfigFields {
        profile: h.profile,
        bit_depth: h.bit_depth,
        color_space: h.color_space,
        full_range: h.color_range,
        subsampling_x: h.subsampling_x,
        subsampling_y: h.subsampling_y,
        width: h.frame_width,
        height: h.frame_height,
    })
}

/// Key-frame header facts (VP9 bitstream spec §6.2 / §7.2) the `vpcC`
/// configuration record is built from.
#[doc(hidden)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vp9ConfigFields {
    pub profile: u8,
    /// 8 / 10 / 12.
    pub bit_depth: u8,
    /// `color_space` code, §7.2 (0 unknown … 7 sRGB).
    pub color_space: u8,
    pub full_range: bool,
    pub subsampling_x: bool,
    pub subsampling_y: bool,
    pub width: u32,
    pub height: u32,
}

/// Lowest VP9 level whose picture limits hold a `width × height` picture,
/// as the record's `level` value (level × 10: 1 → 10, 1.1 → 11, …).
///
/// Rows are `(level value, max luma picture size, max width and height)`
/// from the VP9 levels table (`docs/video/vp9/webmproject-vp9-levels-testing.html`).
/// The sample-rate and bitrate limits of a level need timing the
/// elementary stream does not carry, so only the picture limits are
/// applied. Pictures past level 6.2 report 6.2.
fn vp9_level_for_picture(width: u32, height: u32) -> u8 {
    const LEVELS: [(u8, u64, u32); 14] = [
        (10, 36_864, 512),
        (11, 73_728, 768),
        (20, 122_880, 960),
        (21, 245_760, 1344),
        (30, 552_960, 2048),
        (31, 983_040, 2752),
        (40, 2_228_224, 4160),
        (41, 2_228_224, 4160),
        (50, 8_912_896, 8384),
        (51, 8_912_896, 8384),
        (52, 8_912_896, 8384),
        (60, 35_651_584, 16832),
        (61, 35_651_584, 16832),
        (62, 35_651_584, 16832),
    ];
    let samples = u64::from(width) * u64::from(height);
    let side = width.max(height);
    LEVELS
        .iter()
        .find(|&&(_, max_samples, max_side)| samples <= max_samples && side <= max_side)
        .map_or(62, |&(level, _, _)| level)
}

/// Matrix-coefficients code point for a VP9 `color_space` code (see
/// [`build_vp9_config_record`] for the mapping).
fn vp9_matrix_coefficients(color_space: u8) -> u8 {
    match color_space {
        1 => 5,
        2 => 1,
        3 => 6,
        4 => 7,
        5 => 9,
        7 => 0,
        _ => 2,
    }
}

/// Build the VP9 sample-entry configuration record (`vpcC`, a version-1
/// full box body) for a stream with the given key-frame facts.
///
/// Layout, 12 bytes: `version = 1`, 24-bit `flags = 0`, `profile`,
/// `level`, one byte packing `bitDepth` (4 bits) · `chromaSubsampling`
/// (3 bits) · `videoFullRangeFlag` (1 bit), `colourPrimaries`,
/// `transferCharacteristics`, `matrixCoefficients`, and a 16-bit
/// `codecIntializationDataSize = 0`.
///
/// VP9's header states one `color_space` code, which fixes the matrix
/// only: BT.601 → 5, BT.709 → 1, SMPTE-170 → 6, SMPTE-240 → 7,
/// BT.2020 → 9, sRGB → 0 (identity), unknown / reserved → 2
/// (unspecified). Primaries and transfer stay 2 (unspecified).
/// `chromaSubsampling` is 1 for 4:2:0, 2 for 4:2:2 and 3 for 4:4:4;
/// 4:4:0 has no code and yields `None`.
///
/// The field packing and every code above were confirmed against the
/// `vpcC` box a black-box muxer (`ffmpeg -c copy` into MP4) writes for
/// the workspace's VP9 fixtures and for streams encoded with each colour
/// space.
#[doc(hidden)]
pub fn build_vp9_config_record(f: &Vp9ConfigFields) -> Option<Vec<u8>> {
    let chroma = match (f.subsampling_x, f.subsampling_y) {
        (true, true) => 1u8,
        (true, false) => 2,
        (false, false) => 3,
        (false, true) => return None,
    };
    let matrix = vp9_matrix_coefficients(f.color_space);
    Some(vec![
        1, // version
        0,
        0,
        0, // flags
        f.profile,
        vp9_level_for_picture(f.width, f.height),
        (f.bit_depth << 4) | (chroma << 1) | u8::from(f.full_range),
        2, // colourPrimaries: unspecified
        2, // transferCharacteristics: unspecified
        matrix,
        0,
        0, // codecIntializationDataSize
    ])
}

/// Coded picture size of the MPEG-2 sequence header in `unit` (ISO/IEC
/// 13818-2 §6.2.2.1 `horizontal_size_value` / `vertical_size_value`,
/// extended by the §6.2.2.3 sequence extension's size-extension bits
/// when one follows), read with `oxideav-bitstream`.
fn mpeg2_sequence_size(unit: &[u8]) -> Option<(usize, usize)> {
    use oxideav_bitstream::mpeg2;
    let codes = mpeg2::find_start_codes(unit);
    let at = codes.iter().position(|&(code, _)| code == 0xB3)?;
    let seq = mpeg2::parse_sequence_header(&unit[codes[at].1..]).ok()?;
    let (mut w, mut h) = (seq.horizontal_size, seq.vertical_size);
    if let Some(&(0xB5, off)) = codes.get(at + 1)
        && let Ok(ext) = mpeg2::parse_sequence_extension(&unit[off..])
    {
        w |= u32::from(ext.horizontal_size_extension) << 12;
        h |= u32::from(ext.vertical_size_extension) << 12;
    }
    Some((w as usize, h as usize))
}

/// The part a picture plays in display order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PictureKind {
    /// I- and P-pictures: B-pictures decoded later may come before them.
    Reference,
    Bidirectional,
}

/// Kind of the picture in an MPEG-2 unit (`picture_coding_type`, ISO/IEC
/// 13818-2 §6.2.3); `None` for the other framers, whose pictures are
/// delivered as they come. That includes MPEG-4 Part 2: the system
/// decoder opens no session for streams that announce B-VOPs.
fn picture_kind(framer: FrameSplit, unit: &[u8]) -> Option<PictureKind> {
    if framer != FrameSplit::Mpeg2Es {
        return None;
    }
    let at = unit.windows(4).position(|w| w == [0, 0, 1, 0x00])?;
    // temporal_reference(10), picture_coding_type(3)
    match (unit.get(at + 5)? >> 3) & 7 {
        3 => Some(PictureKind::Bidirectional),
        _ => Some(PictureKind::Reference),
    }
}

/// `true` when `unit` holds an MPEG-4 Part 2 I-VOP (`vop_coding_type` 0,
/// ISO/IEC 14496-2 §6.2.5).
fn is_mpeg4_intra(unit: &[u8]) -> bool {
    unit.windows(5)
        .any(|w| w[..4] == [0, 0, 1, 0xB6] && w[4] >> 6 == 0)
}

/// One field of an MPEG-2 frame coded as two pictures
/// (`picture_structure`, ISO/IEC 13818-2 §6.3.10).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct FieldPicture {
    bottom: bool,
    /// The two fields of a frame share it (§6.3.9).
    temporal_reference: u16,
}

impl FieldPicture {
    /// The field picture `unit` holds; `None` for a frame picture and for
    /// the other codecs.
    fn of(framer: FrameSplit, unit: &[u8]) -> Option<Self> {
        if framer != FrameSplit::Mpeg2Es {
            return None;
        }
        let codes = oxideav_bitstream::mpeg2::find_start_codes(unit);
        let at = codes.iter().position(|&(code, _)| code == 0x00)?;
        let header = unit.get(codes[at].1..)?;
        let temporal_reference = u16::from(*header.first()?) << 2 | u16::from(*header.get(1)?) >> 6;
        // picture_coding_extension( ): its id (4 bits), the f_codes (16),
        // intra_dc_precision (2), picture_structure (2).
        let extension = codes[at + 1..]
            .iter()
            .filter(|&&(code, _)| code == 0xB5)
            .filter_map(|&(_, off)| unit.get(off..off + 3))
            .find(|ext| ext[0] >> 4 == 8)?;
        match extension[2] & 3 {
            structure @ (1 | 2) => Some(FieldPicture {
                bottom: structure == 2,
                temporal_reference,
            }),
            _ => None,
        }
    }

    /// Whether `next`, the following picture, is the other field of this
    /// one's frame.
    fn is_completed_by(self, next: FieldPicture) -> bool {
        self.bottom != next.bottom && self.temporal_reference == next.temporal_reference
    }
}

/// The part of an MPEG-4 Part 2 header prefix that describes the stream:
/// up to the Group of VOP header (`00 00 01 B3`, ISO/IEC 14496-2 §6.2.4),
/// whose time code differs at every one and is not configuration.
fn mpeg4_stream_headers(prefix: &[u8]) -> &[u8] {
    match prefix.windows(4).position(|w| w == [0, 0, 1, 0xB3]) {
        Some(at) if at > 0 => &prefix[..at],
        _ => prefix,
    }
}

/// `true` when an MPEG-4 Part 2 header prefix holds a Video Object
/// Layer start code (`00 00 01 20..2F`, ISO/IEC 14496-2 Table 6-3) —
/// a GOV-only prefix does not re-configure the stream.
fn carries_mpeg4_vol(prefix: &[u8]) -> bool {
    prefix
        .windows(4)
        .any(|w| w[0] == 0 && w[1] == 0 && w[2] == 1 && (0x20..=0x2F).contains(&w[3]))
}

// ─────────────────────────── Format description ──────────────────────────────

/// `CMVideoFormatDescriptionCreate` for `(codec_type, width, height)`
/// and, when the decoder needs one, a configuration record: the box body
/// `atom.1` under its four-character name `atom.0`, in
/// `kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms`. The
/// caller owns the result.
pub(crate) fn create_video_format_description(
    vt: &sys::Vtable,
    codec_type: u32,
    (width, height): (u32, u32),
    atom: Option<(&str, &[u8])>,
) -> Result<sys::CMVideoFormatDescriptionRef> {
    // Both dictionaries need the CFType callbacks `cf_dict1` passes:
    // without them keys are compared by address, so VT never finds
    // the entry, and nothing is retained, so releasing our
    // references right after would leave dangling ones inside.
    let extensions: sys::CFDictionaryRef = match atom {
        Some((atom_key, atom_bytes)) => unsafe {
            let data = sys::cf_data(vt, atom_bytes);
            let key = sys::cf_string(vt, atom_key);
            let atoms = sys::cf_dict1(vt, key as sys::CFTypeRef, data as sys::CFTypeRef);
            let atoms_key = sys::cf_string(vt, "SampleDescriptionExtensionAtoms");
            let extensions =
                sys::cf_dict1(vt, atoms_key as sys::CFTypeRef, atoms as sys::CFTypeRef);
            for owned in [
                data as sys::CFTypeRef,
                key as sys::CFTypeRef,
                atoms as sys::CFTypeRef,
                atoms_key as sys::CFTypeRef,
            ] {
                (vt.cf_release)(owned);
            }
            extensions
        },
        None => std::ptr::null_mut(),
    };

    // The description keeps its own copy of the extensions.
    let mut fmt_desc: sys::CMVideoFormatDescriptionRef = std::ptr::null_mut();
    let st = unsafe {
        (vt.cm_video_fmt_create)(
            std::ptr::null_mut(),
            codec_type,
            width as i32,
            height as i32,
            extensions,
            &mut fmt_desc,
        )
    };
    if !extensions.is_null() {
        unsafe { (vt.cf_release)(extensions) };
    }
    if st != K_OS_STATUS_NO_ERROR {
        return Err(cm_format_error(
            &format!("CMVideoFormatDescriptionCreate (codec 0x{codec_type:08x})"),
            st,
        ));
    }
    Ok(fmt_desc)
}

// ─────────────────────────── Decoder ─────────────────────────────────────────

/// Blob-style VTDecompressionSession decoder.
///
/// Used for any codec whose format description can be built from just
/// `(codec_type, width, height)` and whose frames are whole-payload
/// CMBlockBuffers (JPEG, ProRes) or per-picture access units carved from an
/// elementary stream (MPEG-2).
pub struct BlobDecoder {
    codec_id: CodecId,
    codec_type: u32,
    width: usize,
    height: usize,
    framer: FrameSplit,
    /// Optional configuration-record atom supplied to VT via
    /// `kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms`:
    /// from the container (MPEG-4 Part 2) or the stream's own headers.
    /// The pair is `(atom_key, payload)` where `atom_key` is the
    /// four-character atom name (`"esds"` for MPEG-4 Part 2, `"av1C"`
    /// for AV1) and `payload` is the raw atom bytes. Set lazily on the
    /// first packet by the relevant framer (`Mpeg4PartTwoEs` sniffs the
    /// VOL prefix; `Av1Whole` sniffs the Sequence Header OBU). Other
    /// framers leave the field at `None` and the bare
    /// `(codec_type, width, height)` path covers them.
    extradata: Option<(&'static str, Vec<u8>)>,
    /// Label of the frames this decoder delivers (see `pixbuf`): the
    /// container's declared pixel format when VideoToolbox can emit it,
    /// otherwise the codec's native layout (JPEG: read from the SOF of
    /// the first packet). `None` until known.
    target: Option<PixelFormat>,
    /// `kCVPixelFormatType_*` requested from VideoToolbox for `target`,
    /// and the label its buffers natively carry.
    request: Option<(u32, PixelFormat)>,
    /// JPEG is full range by definition (T.871); the 8-bit bi-planar
    /// request families have distinct full-range codes.
    full_range: bool,
    /// Colour signal of the live configuration's header.
    color: ColorSignal,
    /// `target` is the container's declaration (never re-negotiated).
    declared: bool,
    /// The first JPEG's SOF has been vetted (see `send_packet`).
    jpeg_seen: bool,
    session: sys::VTDecompressionSessionRef,
    fmt_desc: sys::CMVideoFormatDescriptionRef,
    state: Arc<Mutex<DecCallbackState>>,
    output_queue: VecDeque<(VideoFrame, Shape)>,
    /// The last reference picture of an MPEG-2 stream: it is shown after the B-pictures that follow it in decode order,
    /// that is when the next reference picture arrives.
    held: Option<(VideoFrame, Shape)>,
    /// An MPEG-2 field picture whose frame may not be complete yet, with
    /// its unit and timestamp.
    first_field: Option<(FieldPicture, Vec<u8>, Option<i64>)>,
    /// A session was lost: units are passed over until one a new session
    /// can start with.
    resync: bool,
    pts_counter: i64,
    flushed: bool,
    /// Hardware-acceleration policy from `options["hardware"]`.
    hw_mode: Option<HardwareMode>,
    /// Stream-level output description and its change generation.
    shape: ShapeTracker,
}

// SAFETY: VTDecompressionSession is documented thread-safe; we never share
// the raw pointer across threads concurrently.
unsafe impl Send for BlobDecoder {}

impl BlobDecoder {
    pub fn make(
        codec_id: &str,
        codec_type: u32,
        params: &CodecParameters,
    ) -> Result<Box<dyn Decoder>> {
        Self::make_with_framer(codec_id, codec_type, FrameSplit::Whole, params)
    }

    pub fn make_with_framer(
        codec_id: &str,
        codec_type: u32,
        framer: FrameSplit,
        params: &CodecParameters,
    ) -> Result<Box<dyn Decoder>> {
        sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;
        let width = params.width.unwrap_or(0) as usize;
        let height = params.height.unwrap_or(0) as usize;
        if width == 0 || height == 0 {
            return Err(Error::invalid(
                "blob decoder requires width/height in CodecParameters",
            ));
        }
        let full_range = codec_type == K_CM_VIDEO_CODEC_TYPE_JPEG;
        // Negotiate the output label. A declared layout VideoToolbox has
        // no pixel format for is a typed `Unsupported` so the registry
        // falls back to the pure-Rust decoder rather than getting
        // mislabelled frames.
        let target = match params.pixel_format {
            Some(pf) => Some(pf),
            None if full_range => None, // read from the SOF of the first packet
            None => Some(native_label_for_codec(codec_type)),
        };
        let request = match target {
            Some(pf) => Some(pixbuf::request_for_label(pf, full_range).ok_or_else(|| {
                Error::unsupported(format!(
                    "videotoolbox: cannot deliver {codec_id} frames as {pf:?}"
                ))
            })?),
            None => None,
        };
        // MP4, MOV and Matroska keep the MPEG-4 Part 2 headers (the esds
        // DecoderSpecificInfo) in the track description, and nothing
        // makes the stream repeat them.
        let extradata = (framer == FrameSplit::Mpeg4PartTwoEs
            && carries_mpeg4_vol(&params.extradata))
        .then(|| {
            let headers = mpeg4_stream_headers(&params.extradata);
            ("esds", build_mpeg4_part_two_esds(headers))
        });
        let mut shape = ShapeTracker::new(CodecId::new(codec_id));
        shape.predict(
            Some(width as u32),
            Some(height as u32),
            target,
            ColorSignal::unspecified(),
        );
        let mut decoder = BlobDecoder {
            codec_id: CodecId::new(codec_id),
            codec_type,
            width,
            height,
            framer,
            extradata,
            target,
            request,
            full_range,
            color: ColorSignal::unspecified(),
            declared: params.pixel_format.is_some(),
            jpeg_seen: false,
            session: std::ptr::null_mut(),
            fmt_desc: std::ptr::null_mut(),
            state: DecCallbackState::new(),
            output_queue: VecDeque::new(),
            held: None,
            first_field: None,
            resync: false,
            pts_counter: 0,
            flushed: false,
            hw_mode: params.options.get("hardware").and_then(parse_hardware_mode),
            shape,
        };
        // With the headers at hand the system can refuse the stream now,
        // while the caller can still pick another decoder.
        if decoder.extradata.is_some() {
            decoder.ensure_session()?;
        }
        Ok(Box::new(decoder))
    }

    fn ensure_session(&mut self) -> Result<()> {
        if !self.session.is_null() {
            return Ok(());
        }
        let vt = sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;

        // VP9 / AV1: VideoToolbox only offers some decoders to processes
        // that asked for them. Make that request (once per process and
        // codec type, no-op for every other type and on systems without
        // the entry point) before the session is created.
        sys::ensure_supplemental_decoder(self.codec_type);

        // The configuration record goes along when there is one (MPEG-4
        // Part 2 ESDS, VP9 vpcC, AV1 av1C); JPEG, ProRes and MPEG-2 need
        // none.
        let fmt_desc = create_video_format_description(
            vt,
            self.codec_type,
            (self.width as u32, self.height as u32),
            self.extradata
                .as_ref()
                .map(|(key, bytes)| (*key, bytes.as_slice())),
        )?;

        // Destination attributes: the pixel format negotiated for the
        // target label (`pixbuf::request_for_label`), keyed by the
        // framework's own `kCVPixelBufferPixelFormatTypeKey` so the
        // request is honoured.
        let (fourcc, _) = self
            .request
            .unwrap_or((pixbuf::FOURCC_420V, PixelFormat::Yuv420P));
        let pixel_fmt_num = unsafe { cf_number_i32(vt, fourcc as i32) };
        let dest_attrs = unsafe {
            sys::cf_dict1(
                vt,
                vt.cv_pixel_format_type_key,
                pixel_fmt_num as sys::CFTypeRef,
            )
        };

        let state_raw = Arc::as_ptr(&self.state) as *mut c_void;
        let record = sys::VTDecompressionOutputCallbackRecord {
            decomp_output_callback: dec_callback,
            decomp_output_ref_con: state_raw,
        };

        // Optional decoder-specification dictionary from
        // `options["hardware"]` (require / enable / disable hardware
        // acceleration). NULL keeps VT's default policy.
        let hw_spec = match self.hw_mode {
            Some(mode) => unsafe { build_hw_spec_dict(vt, mode, false) },
            None => std::ptr::null_mut(),
        };

        let mut session = std::ptr::null_mut();
        let status = unsafe {
            (vt.vt_decomp_create)(
                std::ptr::null_mut(),
                fmt_desc,
                hw_spec,
                dest_attrs,
                &record,
                &mut session,
            )
        };

        unsafe {
            if !hw_spec.is_null() {
                (vt.cf_release)(hw_spec);
            }
            (vt.cf_release)(dest_attrs);
            (vt.cf_release)(pixel_fmt_num);
        }

        if status != K_OS_STATUS_NO_ERROR {
            unsafe { (vt.cf_release)(fmt_desc) };
            let context = format!(
                "VTDecompressionSessionCreate (codec 0x{:08x})",
                self.codec_type
            );
            // A VP9 session is created from the configuration record of
            // the stream's first key frame. Without one (the stream was
            // entered on an inter frame, or its sampling has no record
            // code) the refusal says nothing about the data being
            // wrong — report "not here" so the caller can pick another
            // decoder.
            if self.codec_type == K_CM_VIDEO_CODEC_TYPE_VP9 && self.extradata.is_none() {
                return Err(Error::unsupported(format!(
                    "{context}: OSStatus {} (no VP9 configuration record: \
                     the stream did not start on a key frame with a describable layout)",
                    sys::describe_os_status(status)
                )));
            }
            return Err(vt_session_error(&context, status));
        }

        self.session = session;
        // The session retains fmt_desc; we keep our own ref too so we can
        // hand it to subsequent CMSampleBuffer creates.
        self.fmt_desc = fmt_desc;
        Ok(())
    }

    /// Decode one picture, on a session built for it when it re-configures
    /// the stream (a picture header of another size, a new configuration
    /// record) or when the system took the last one away.
    fn decode_unit(&mut self, unit: &[u8], pts: Option<i64>) -> Result<()> {
        if self.resync && !self.is_random_access(unit) {
            return Ok(());
        }
        // Pictures of the old session are drained first.
        if let Some(next) = self.coded_config(unit) {
            self.reconfigure(next)?;
        }
        self.ensure_session()?;
        let mut status = self.submit_frame(unit, pts)?;
        if sys::is_session_lost(status) {
            // The system took the session away. Replace it here if
            // decoding can start at this unit, else at the next where
            // it can; the error tells why there is a gap.
            self.teardown_session();
            self.resync = true;
            if self.is_random_access(unit) {
                self.ensure_session()?;
                status = self.submit_frame(unit, pts)?;
            }
        }
        if status != K_OS_STATUS_NO_ERROR {
            if sys::is_session_lost(status) {
                self.teardown_session();
            }
            self.pull_frames();
            return Err(vt_decode_error("VTDecompressionSessionDecodeFrame", status));
        }
        self.resync = false;
        self.pull_frames_as(picture_kind(self.framer, unit), pts);
        Ok(())
    }

    /// Decode one unit on the live session. Returns the status of the
    /// call, or the one its callback got when that says the session is
    /// lost; other callback errors stay with [`Self::take_error`].
    fn submit_frame(&mut self, frame_bytes: &[u8], pts: Option<i64>) -> Result<sys::OSStatus> {
        if frame_bytes.is_empty() {
            return Ok(K_OS_STATUS_NO_ERROR);
        }
        let vt = sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;

        // Copy frame into a CMBlockBuffer the way the H.264 path does it.
        let data_copy = unsafe {
            let p = libc_malloc(frame_bytes.len());
            if p.is_null() {
                return Err(Error::resource_exhausted(
                    "malloc for CMBlockBuffer data failed",
                ));
            }
            std::ptr::copy_nonoverlapping(frame_bytes.as_ptr(), p as *mut u8, frame_bytes.len());
            p
        };

        let mut block_buf: sys::CMBlockBufferRef = std::ptr::null_mut();
        let status = unsafe {
            (vt.cm_block_create_with_mem)(
                std::ptr::null_mut(),
                data_copy,
                frame_bytes.len(),
                std::ptr::null_mut(),
                std::ptr::null(),
                0,
                frame_bytes.len(),
                0,
                &mut block_buf,
            )
        };
        if status != K_OS_STATUS_NO_ERROR {
            // Not handed over: still ours to free.
            unsafe { libc_free(data_copy) };
            return Err(vt_error("CMBlockBufferCreateWithMemoryBlock", status));
        }

        let pts_eff = pts.unwrap_or(self.pts_counter);
        self.pts_counter += 1;
        let timing = CMSampleTimingInfo {
            duration: CMTime::make(1, 30),
            presentation_time_stamp: CMTime::make(pts_eff, 1_000_000),
            decode_time_stamp: CMTime::invalid(),
        };
        let sample_size = frame_bytes.len();

        let mut sample_buf: sys::CMSampleBufferRef = std::ptr::null_mut();
        let status = unsafe {
            (vt.cm_sample_create_ready)(
                std::ptr::null_mut(),
                block_buf,
                self.fmt_desc,
                1,
                1,
                &timing,
                1,
                &sample_size,
                &mut sample_buf,
            )
        };
        unsafe { (vt.cf_release)(block_buf) };
        if status != K_OS_STATUS_NO_ERROR {
            return Err(vt_error("CMSampleBufferCreateReady", status));
        }

        let dec_status = unsafe {
            (vt.vt_decomp_decode)(
                self.session,
                sample_buf,
                0,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            )
        };
        unsafe { (vt.cf_release)(sample_buf) };
        if dec_status == K_OS_STATUS_NO_ERROR {
            unsafe { (vt.vt_decomp_finish)(self.session) };
        }
        let lost = self.state.lock().ok().and_then(|mut g| g.lost.take());
        Ok(lost.unwrap_or(dec_status))
    }

    /// Invalidate and release the live session. Decoding is synchronous,
    /// so its pictures are already with the callback state.
    fn teardown_session(&mut self) {
        if let Ok(vt) = sys::vtable() {
            // Per VTDecompressionSession.h: invalidate to tear the
            // session down, then CFRelease the object reference —
            // sessions are CF objects and invalidating alone leaks them.
            unsafe {
                if !self.session.is_null() {
                    // The callback writes to `self.state` through a plain
                    // pointer: let the last one return first. Apple does
                    // not say whether invalidating waits for them.
                    (vt.vt_decomp_wait)(self.session);
                    (vt.vt_decomp_invalidate)(self.session);
                    (vt.cf_release)(self.session);
                }
                if !self.fmt_desc.is_null() {
                    (vt.cf_release)(self.fmt_desc);
                }
            }
        }
        self.session = std::ptr::null_mut();
        self.fmt_desc = std::ptr::null_mut();
    }

    /// Whether a fresh session can start decoding at `unit`: every JPEG
    /// and ProRes picture; for the others a unit that carries the
    /// stream's headers, or an MPEG-4 I-VOP (the VOL is in the session's
    /// configuration record).
    fn is_random_access(&self, unit: &[u8]) -> bool {
        match (self.framer, self.codec_type) {
            (FrameSplit::Whole, K_CM_VIDEO_CODEC_TYPE_VP9) => vp9_key_frame_header(unit).is_some(),
            (FrameSplit::Whole, _) => true,
            (FrameSplit::Mpeg4PartTwoEs, _) => is_mpeg4_intra(unit),
            _ => self.header_config(unit).is_some(),
        }
    }

    /// The session configuration `unit` calls for, when it differs from
    /// the live one: the coded picture size its own header states
    /// (JPEG SOF, T.81 §B.2.2; MPEG-2 sequence header + sequence
    /// extension, ISO/IEC 13818-2 §6.2.2 / §6.2.2.3; VP9 key-frame
    /// uncompressed header, §6.2; AV1 sequence header
    /// `max_frame_{width,height}_minus_1`, §5.5) and, for the codecs
    /// whose session takes a configuration record, the record rebuilt
    /// from the unit's in-band headers (AV1 `av1C`, MPEG-4 Part 2
    /// `esds` from a new VOL). `None` when the unit carries no such
    /// header or it matches the live configuration.
    fn coded_config(&self, unit: &[u8]) -> Option<CodedConfig> {
        let next = self.header_config(unit)?;
        let size_changed = next.size != (self.width, self.height);
        let atom_changed = next.atom.is_some() && self.extradata != next.atom;
        let layout_changed = !self.declared && next.layout.is_some() && self.target != next.layout;
        (size_changed || atom_changed || layout_changed).then_some(next)
    }

    /// The configuration stated by the headers in `unit`, if any.
    fn header_config(&self, unit: &[u8]) -> Option<CodedConfig> {
        let current = (self.width, self.height);
        let next = match self.framer {
            FrameSplit::Whole => match self.codec_type {
                K_CM_VIDEO_CODEC_TYPE_JPEG => CodedConfig::sized(jpeg_sof_size(unit)?),
                K_CM_VIDEO_CODEC_TYPE_VP9 => {
                    let h = vp9_key_frame_header(unit)?;
                    CodedConfig {
                        size: (h.frame_width as usize, h.frame_height as usize),
                        atom: vp9_config_record_for(unit).map(|r| ("vpcC", r)),
                        layout: chroma_layout(h.subsampling_x, h.subsampling_y, h.bit_depth),
                        color: ColorSignal::from_code_points(
                            2,
                            2,
                            vp9_matrix_coefficients(h.color_space),
                            h.color_range,
                        ),
                    }
                }
                _ => return None,
            },
            FrameSplit::Mpeg2Es => CodedConfig::sized(mpeg2_sequence_size(unit)?),
            FrameSplit::Av1Whole => {
                let sh = extract_av1_sequence_header_obu(unit).filter(|s| !s.is_empty())?;
                let atom = Some(("av1C", build_av1c_config_record(sh)));
                match sequence_header_payload(sh)
                    .and_then(|p| oxideav_bitstream::av1::parse_sequence_header(p).ok())
                {
                    Some(s) => {
                        let c = &s.color_config;
                        let (cp, tc, mc) = c.color_description.unwrap_or((2, 2, 2));
                        CodedConfig {
                            color: ColorSignal::from_code_points(cp, tc, mc, c.color_range),
                            size: (s.max_frame_width() as usize, s.max_frame_height() as usize),
                            atom,
                            // VT delivers monochrome streams as 4:2:0.
                            layout: chroma_layout(
                                c.subsampling_x || c.monochrome,
                                c.subsampling_y || c.monochrome,
                                c.bit_depth,
                            ),
                        }
                    }
                    None => CodedConfig {
                        atom,
                        ..CodedConfig::sized(current)
                    },
                }
            }
            FrameSplit::Mpeg4PartTwoEs => {
                let vol = extract_mpeg4_part_two_vol(unit).filter(|v| carries_mpeg4_vol(v))?;
                CodedConfig {
                    atom: Some(("esds", build_mpeg4_part_two_esds(mpeg4_stream_headers(vol)))),
                    ..CodedConfig::sized(current)
                }
            }
        };
        (next.size.0 > 0 && next.size.1 > 0).then_some(next)
    }

    /// Adopt `next`: drain and release the live session (its pictures
    /// enter the output queue, still in the old shape), then record the
    /// new size / configuration record for the next `ensure_session`.
    /// Before the first frame the stated description follows the new
    /// size.
    fn reconfigure(&mut self, next: CodedConfig) -> Result<()> {
        if !self.session.is_null() {
            self.teardown_session();
            self.pull_frames();
            // The new configuration opens with a random-access picture:
            // nothing after it is shown before the old ones.
            self.output_queue.extend(self.held.take());
        }
        (self.width, self.height) = next.size;
        if next.atom.is_some() {
            self.extradata = next.atom;
        }
        self.color = next.color;
        // A header that states its own layout decides the label, unless
        // the container declared one. The range picks the flavour of the
        // pixel format either way, so samples come out as coded.
        if let Some(label) = next
            .layout
            .and(self.target.filter(|_| self.declared).or(next.layout))
        {
            let full_range = self.full_range || self.color.range == ColorRange::Full;
            let request = pixbuf::request_for_label(label, full_range).ok_or_else(|| {
                Error::unsupported(format!(
                    "videotoolbox: cannot deliver {} frames as {label:?}",
                    self.codec_id
                ))
            })?;
            self.target = Some(label);
            self.request = Some(request);
        }
        self.shape.predict(
            Some(self.width as u32),
            Some(self.height as u32),
            self.target,
            self.color,
        );
        Ok(())
    }

    /// Move the callback's frames into the output queue, converting each
    /// from the layout VideoToolbox delivered into the negotiated target
    /// label. A frame that cannot be brought to the target is an error
    /// (recorded, surfaced on the next call) — never a mislabelled frame.
    fn pull_frames(&mut self) {
        self.pull_frames_as(None, None);
    }

    /// [`Self::pull_frames`] for the picture of a unit that was submitted
    /// with `pts` (`None`: a further picture of its packet, whose time is
    /// not known), putting it in display order when its `kind` is known:
    /// VideoToolbox returns them in decode order, where a reference
    /// picture comes before the B-pictures shown ahead of it (ISO/IEC
    /// 13818-2 §6.1.1.11).
    fn pull_frames_as(&mut self, kind: Option<PictureKind>, pts: Option<i64>) {
        let Ok(mut g) = self.state.lock() else {
            return;
        };
        while let Some((f, native, (width, height))) = g.frames.pop_front() {
            let target = self.target.unwrap_or(native);
            match pixbuf::deliver_as(f, native, target) {
                Some(mut frame) => {
                    // Not the filler stamp of a unit without one.
                    frame.pts = pts;
                    let shape = Shape {
                        width,
                        height,
                        pixel_format: target,
                        color: self.color,
                    };
                    let due = match kind {
                        None | Some(PictureKind::Bidirectional) => Some((frame, shape)),
                        Some(PictureKind::Reference) => self.held.replace((frame, shape)),
                    };
                    self.output_queue.extend(due);
                }
                None => {
                    g.error = Some(Error::unsupported(format!(
                        "VideoToolbox delivered {native:?} frames but the stream is labelled {target:?}"
                    )));
                }
            }
        }
    }

    /// Error recorded by the output callback since the last check, as a
    /// typed error. Taken (cleared) so one bad frame does not latch the
    /// session.
    fn take_error(&self) -> Option<Error> {
        self.state.lock().ok().and_then(|mut g| g.error.take())
    }
}

impl Drop for BlobDecoder {
    fn drop(&mut self) {
        self.teardown_session();
    }
}

impl Decoder for BlobDecoder {
    fn codec_id(&self) -> &CodecId {
        &self.codec_id
    }

    fn send_packet(&mut self, packet: &Packet) -> Result<()> {
        self.flushed = false;

        // Surface (and clear) any error the async callback recorded since
        // the last call. `take()` keeps one bad frame from latching the
        // session into a permanent error state — VT decode errors are
        // per-frame, and the session remains usable for the next access
        // unit.
        if let Some(e) = self.take_error() {
            return Err(e);
        }

        // JPEG: the SOF of the first frame decides whether VideoToolbox
        // can deliver this picture truthfully, and (when the container
        // declared no layout) which label it carries. Measured on the
        // M-series media engine and on VT's own software path alike: the
        // JPEG decompressor decodes every source at 4:2:0 — a 4:2:2 or
        // 4:4:4 request only adds a pixel-transfer upsample (chroma
        // ≈ 32 dB vs the real samples, luma broken at odd sizes), 4:4:0
        // and 4:1:1 scans fail outright, CMYK is rejected. So the VT JPEG
        // decoder claims 4:2:0 and single-component sources only; the
        // rest is a typed `Unsupported` and the registry falls back to
        // the pure-Rust decoder, which decodes them exactly.
        if !self.jpeg_seen && self.full_range && !packet.data.is_empty() {
            let label = jpeg_sof_label(&packet.data).ok_or_else(|| {
                Error::unsupported(
                    "videotoolbox: JPEG frame type (precision / components / process) \
                     is not one VideoToolbox decodes",
                )
            })?;
            if !matches!(label, PixelFormat::YuvJ420P | PixelFormat::Gray8) {
                return Err(Error::unsupported(format!(
                    "videotoolbox: JPEG decodes {label:?} scans at 4:2:0 only; \
                     leaving them to the pure-Rust decoder"
                )));
            }
            match self.target {
                Some(t) if !pixbuf::same_layout(t, label) => {
                    return Err(Error::unsupported(format!(
                        "videotoolbox: JPEG scan is {label:?} but the stream is labelled {t:?}"
                    )));
                }
                Some(_) => {}
                None => {
                    self.target = Some(label);
                    self.request = pixbuf::request_for_label(label, true);
                    self.shape.predict(
                        Some(self.width as u32),
                        Some(self.height as u32),
                        Some(label),
                        self.color,
                    );
                }
            }
            self.jpeg_seen = true;
        } else if self.full_range && !packet.data.is_empty() {
            // Every later JPEG: a declared label must keep matching the
            // scan; an undeclared stream switching between the two
            // layouts VideoToolbox delivers truthfully (4:2:0 colour and
            // greyscale) gets a session asking for the new one.
            let label = jpeg_sof_label(&packet.data);
            match (self.target, label) {
                (Some(t), Some(l)) if pixbuf::same_layout(t, l) => {}
                (Some(t), Some(l)) if self.declared => {
                    return Err(Error::unsupported(format!(
                        "videotoolbox: JPEG scan is {l:?} but the stream is labelled {t:?}"
                    )));
                }
                (_, Some(l @ (PixelFormat::YuvJ420P | PixelFormat::Gray8))) => {
                    let size = jpeg_sof_size(&packet.data).unwrap_or((self.width, self.height));
                    self.target = Some(l);
                    self.request = pixbuf::request_for_label(l, true);
                    self.reconfigure(CodedConfig::sized(size))?;
                }
                _ => {}
            }
        }

        // Before the session exists, and when the container gave none,
        // sniff the codec's configuration record out of the first packet
        // so it can be supplied to VT as a
        // SampleDescriptionExtensionAtoms entry. Two paths today:
        //
        // * MPEG-4 Part 2: VT enforces VOL-via-extension-atoms on some hosts.
        //   Extract the VOL prefix (bytes before the first VOP start code)
        //   and wrap it in an ESDS atom.
        // * AV1: VT on some hosts enforces the Sequence Header OBU be
        //   supplied via av1C extension atoms rather than extracted from the
        //   first temporal unit. Extract the Sequence Header OBU and wrap it
        //   in an AV1CodecConfigurationRecord (av1C atom).
        //
        // Both paths share the `extradata: Option<(atom_key, bytes)>` field;
        // `ensure_session` plumbs whichever is present into the
        // SampleDescriptionExtensionAtoms dictionary.
        if self.session.is_null() && self.extradata.is_none() {
            match self.framer {
                FrameSplit::Mpeg4PartTwoEs => {
                    if let Some(vol) = extract_mpeg4_part_two_vol(&packet.data)
                        && !vol.is_empty()
                    {
                        let headers = mpeg4_stream_headers(vol);
                        self.extradata = Some(("esds", build_mpeg4_part_two_esds(headers)));
                    }
                }
                FrameSplit::Av1Whole => {
                    if let Some(sh) = extract_av1_sequence_header_obu(&packet.data)
                        && !sh.is_empty()
                    {
                        self.extradata = Some(("av1C", build_av1c_config_record(sh)));
                    }
                }
                FrameSplit::Whole if self.codec_type == K_CM_VIDEO_CODEC_TYPE_VP9 => {
                    if let Some(record) = vp9_config_record_for(&packet.data) {
                        self.extradata = Some(("vpcC", record));
                    }
                }
                _ => {}
            }
        }

        // Carve the packet into access units: container-framed codecs
        // (JPEG / ProRes / VP9 / AV1) submit the packet verbatim; the
        // elementary-stream framers split per picture, and only the first
        // unit inherits the packet's PTS (the rest get sequential synthetic
        // timestamps so VT keeps a monotone presentation timeline).
        let units: Vec<&[u8]> = match self.framer {
            FrameSplit::Whole | FrameSplit::Av1Whole => vec![&packet.data[..]],
            FrameSplit::Mpeg2Es => split_mpeg2_access_units(&packet.data),
            FrameSplit::Mpeg4PartTwoEs => split_mpeg4_part_two_access_units(&packet.data),
        };
        let mut unpaired = Ok(());
        for (idx, unit) in units.iter().enumerate() {
            let pts = if idx == 0 { packet.pts } else { None };
            let field = FieldPicture::of(self.framer, unit);
            // A frame coded as two field pictures is still one frame for
            // VideoToolbox: both go in one sample, and one image buffer
            // comes back.
            if let Some((first, mut both, first_pts)) = self.first_field.take() {
                if field.is_some_and(|f| first.is_completed_by(f)) {
                    both.extend_from_slice(unit);
                    self.decode_unit(&both, first_pts)?;
                    continue;
                }
                // Its error must not cost the current picture.
                unpaired = unpaired.and(self.decode_unit(&both, first_pts));
            }
            match field {
                Some(field) => self.first_field = Some((field, unit.to_vec(), pts)),
                None => self.decode_unit(unit, pts)?,
            }
        }
        // Decoding is synchronous here (no decode flags), so an error the
        // callback recorded for *this* packet is already visible: report
        // it now rather than on a next call that may never come (a
        // single-frame still would otherwise decode to nothing, silently).
        if let Some(e) = self.take_error() {
            return Err(e);
        }
        unpaired
    }

    fn receive_frame(&mut self) -> Result<Frame> {
        if let Some(&(_, shape)) = self.output_queue.front() {
            if self.shape.announce(shape)
                && let Some(p) = self.shape.params()
            {
                return Ok(Frame::StreamParams(Box::new(p)));
            }
            if let Some((f, _)) = self.output_queue.pop_front() {
                return Ok(Frame::Video(f));
            }
        }
        if let Some(e) = self.take_error() {
            return Err(e);
        }
        Err(if self.flushed {
            Error::Eof
        } else {
            Error::NeedMore
        })
    }

    fn flush(&mut self) -> Result<()> {
        // The other field of the last frame is not coming.
        let last_field = match self.first_field.take() {
            Some((_, unit, pts)) => self.decode_unit(&unit, pts),
            None => Ok(()),
        };
        if !self.session.is_null()
            && let Ok(vt) = sys::vtable()
        {
            unsafe { (vt.vt_decomp_wait)(self.session) };
        }
        self.pull_frames();
        self.output_queue.extend(self.held.take());
        self.flushed = true;
        if let Some(e) = self.take_error() {
            return Err(e);
        }
        last_field
    }

    fn reset(&mut self) -> Result<()> {
        // Drop in-flight and queued output; keep the session (every
        // payload these codecs take is self-describing or starts at a
        // random-access point after a seek). The output description is
        // kept too: a first frame of another shape after the seek is
        // announced like any other change.
        if !self.session.is_null()
            && let Ok(vt) = sys::vtable()
        {
            unsafe { (vt.vt_decomp_wait)(self.session) };
        }
        if let Ok(mut g) = self.state.lock() {
            g.frames.clear();
            g.error = None;
        }
        self.output_queue.clear();
        self.held = None;
        self.first_field = None;
        self.flushed = false;
        Ok(())
    }

    fn output_pixel_format(&self) -> Option<PixelFormat> {
        self.output_params().and_then(|p| p.pixel_format)
    }

    fn output_params(&self) -> Option<CodecParameters> {
        self.shape.params()
    }

    fn output_params_generation(&self) -> u64 {
        self.shape.generation()
    }
}

/// Planar label of a VP9 / AV1 sample layout.
fn chroma_layout(sub_x: bool, sub_y: bool, bit_depth: u8) -> Option<PixelFormat> {
    let chroma_format_idc = match (sub_x, sub_y) {
        (true, true) => 1,
        (true, false) => 2,
        (false, false) => 3,
        (false, true) => return None,
    };
    layout_label(chroma_format_idc, u32::from(bit_depth))
}

/// Default output label of a blob codec when the container declares no
/// pixel format: 8-bit 4:2:0 for the MPEG / VP9 / AV1 / VVC family,
/// 10-bit 4:2:2 for the ProRes 422 flavours and 16-bit 4:4:4 words for
/// the ProRes 4444 flavours (their 12-bit samples arrive MSB-aligned in
/// VideoToolbox's 16-bit bi-planar buffer).
fn native_label_for_codec(codec_type: u32) -> PixelFormat {
    match codec_type {
        K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422
        | K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_HQ
        | K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_LT
        | K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_PROXY => PixelFormat::Yuv422P10Le,
        K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_4444 | K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_4444_XQ => {
            PixelFormat::Yuv444P16Le
        }
        _ => PixelFormat::Yuv420P,
    }
}

// ─────────────────────────── Callback state (encode) ─────────────────────────

struct EncCallbackState {
    packets: VecDeque<Encoded>,
    error: Option<String>,
}

impl EncCallbackState {
    fn new() -> Arc<Mutex<Self>> {
        Arc::new(Mutex::new(Self {
            packets: VecDeque::new(),
            error: None,
        }))
    }
}

unsafe extern "C" fn enc_callback(
    output_callback_ref_con: *mut c_void,
    _source_frame_ref_con: *mut c_void,
    status: i32,
    _info_flags: u32,
    sample_buffer: sys::CMSampleBufferRef,
) {
    let state_ptr = output_callback_ref_con as *const Mutex<EncCallbackState>;
    let state = unsafe { &*state_ptr };
    let mut guard = match state.lock() {
        Ok(g) => g,
        Err(_) => return,
    };

    if status != K_OS_STATUS_NO_ERROR {
        guard.error = Some(format!(
            "VT blob-encode callback: OSStatus {}",
            sys::describe_os_status(status)
        ));
        return;
    }
    if sample_buffer.is_null() {
        return;
    }

    let vt = match sys::vtable() {
        Ok(v) => v,
        Err(e) => {
            guard.error = Some(format!("vtable in blob enc callback: {e}"));
            return;
        }
    };

    let block_buf = unsafe { (vt.cm_sample_get_data_buffer)(sample_buffer) };
    if block_buf.is_null() {
        guard.error = Some("CMSampleBufferGetDataBuffer returned null".to_string());
        return;
    }
    let total_len = unsafe { (vt.cm_block_get_data_length)(block_buf) };
    let mut data = vec![0u8; total_len];
    let st = unsafe {
        (vt.cm_block_copy_data)(block_buf, 0, total_len, data.as_mut_ptr() as *mut c_void)
    };
    if st != K_OS_STATUS_NO_ERROR {
        guard.error = Some(format!(
            "CMBlockBufferCopyDataBytes: {}",
            sys::describe_os_status(st)
        ));
        return;
    }
    // No NAL conversion — JPEG/ProRes are already self-contained frames,
    // every one a sync sample.
    let encoded = unsafe { Encoded::new(vt, sample_buffer, data, true) };
    guard.packets.push_back(encoded);
}

// ─────────────────────────── Encoder ─────────────────────────────────────────

pub struct BlobEncoder {
    codec_id: CodecId,
    session: sys::VTCompressionSessionRef,
    state: Arc<Mutex<EncCallbackState>>,
    output_queue: VecDeque<Packet>,
    output_params: CodecParameters,
    pts_counter: i64,
    width: usize,
    height: usize,
    /// `kCVPixelFormatType_*` of the frames handed over.
    input_format: u32,
    /// Per-frame duration in the output time base (µs), derived from the
    /// caller's frame rate. `None` when no cadence is known.
    frame_duration_us: Option<i64>,
}

// SAFETY: VTCompressionSessionRef is documented thread-safe.
unsafe impl Send for BlobEncoder {}

impl BlobEncoder {
    pub fn make(
        codec_id: &str,
        codec_type: u32,
        params: &CodecParameters,
    ) -> Result<Box<dyn Encoder>> {
        let vt = sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;
        let input_format = input_pixel_format(params)?;

        let width = params.width.unwrap_or(320) as usize;
        let height = params.height.unwrap_or(240) as usize;

        let state = EncCallbackState::new();
        let state_raw = Arc::into_raw(Arc::clone(&state)) as *mut c_void;

        // Optional encoder-specification dictionary from
        // `options["hardware"]` (require / enable / disable hardware
        // acceleration). NULL keeps VT's default policy.
        let hw_spec = match params.options.get("hardware").and_then(parse_hardware_mode) {
            Some(mode) => unsafe { build_hw_spec_dict(vt, mode, true) },
            None => std::ptr::null_mut(),
        };

        let mut session: sys::VTCompressionSessionRef = std::ptr::null_mut();
        let status = unsafe {
            (vt.vt_comp_create)(
                std::ptr::null_mut(),
                width as i32,
                height as i32,
                codec_type,
                hw_spec,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                enc_callback,
                state_raw,
                &mut session,
            )
        };
        if !hw_spec.is_null() {
            unsafe { (vt.cf_release)(hw_spec) };
        }

        if status != K_OS_STATUS_NO_ERROR {
            // Reclaim the leaked Arc.
            let _ = unsafe { Arc::from_raw(state_raw as *const Mutex<EncCallbackState>) };
            return Err(vt_error(
                &format!("VTCompressionSessionCreate (codec 0x{codec_type:08x})"),
                status,
            ));
        }

        // RealTime + AllowFrameReordering=false keep the test deterministic.
        // Both properties are CFBooleans.
        let reorder_key = unsafe { cf_string(vt, "AllowFrameReordering") };
        unsafe {
            (vt.vt_session_set_property)(session, reorder_key, vt.cf_boolean_false);
            (vt.cf_release)(reorder_key);
        }
        let rt_key = unsafe { cf_string(vt, "RealTime") };
        unsafe {
            (vt.vt_session_set_property)(session, rt_key, vt.cf_boolean_true);
            (vt.cf_release)(rt_key);
        }

        // AverageBitRate — caller-supplied `bit_rate` (bits per second) is
        // forwarded as a CFNumber-i32 to `kVTCompressionPropertyKey_AverageBitRate`.
        // VT's JPEG encoder honours it (rate-capped quality); VT's ProRes
        // encoder does not (ProRes is fixed-CBR per profile) and silently
        // ignores the property. Failure to set is non-fatal.
        if let Some(bps) = params.bit_rate {
            let clamped = bps.min(i32::MAX as u64) as i32;
            let br_val = unsafe { cf_number_i32(vt, clamped) };
            let br_key = unsafe { cf_string(vt, "AverageBitRate") };
            unsafe {
                (vt.vt_session_set_property)(session, br_key, br_val);
                (vt.cf_release)(br_key);
                (vt.cf_release)(br_val);
            }
        }

        // Quality — `options["quality"]` as a Float32 in `[0.0, 1.0]`.
        // The MJPEG encoder uses this as its primary knob (it maps onto
        // the JPEG quality scale that drives the standard quant tables).
        // The ProRes encoder accepts the property but treats it as a
        // hint; profile selection (via codec type) is the main lever.
        if let Some(q_raw) = params.options.get("quality")
            && let Ok(q) = q_raw.parse::<f32>()
            && q.is_finite()
            && (0.0..=1.0).contains(&q)
        {
            let q_val = unsafe { sys::cf_number_f32(vt, q) };
            let q_key = unsafe { cf_string(vt, "Quality") };
            unsafe {
                (vt.vt_session_set_property)(session, q_key, q_val);
                (vt.cf_release)(q_key);
                (vt.cf_release)(q_val);
            }
        }

        // MaxKeyFrameInterval — `options["keyframe_interval"]` (frames).
        // Per `VTCompressionProperties.h` the property is CFNumber<int>
        // and accepts 0 as "no forced cadence". MJPEG (intra-only) sees
        // every frame as a keyframe regardless of the property; ProRes
        // is also intra-only, so VT silently ignores the property here.
        // The plumbing is identical to the H.264 / HEVC paths in
        // `encoder.rs` to keep the bridge surface uniform.
        if let Some(kfi_raw) = params.options.get("keyframe_interval")
            && let Some(kfi) = parse_keyframe_interval(kfi_raw)
        {
            let kfi_val = unsafe { cf_number_i32(vt, kfi) };
            let kfi_key = unsafe { cf_string(vt, "MaxKeyFrameInterval") };
            unsafe {
                (vt.vt_session_set_property)(session, kfi_key, kfi_val);
                (vt.cf_release)(kfi_key);
                (vt.cf_release)(kfi_val);
            }
        }

        // MaxKeyFrameIntervalDuration — `options["keyframe_interval_duration"]`
        // (seconds, CFNumber<Float64>). Same SDK property as the H.264 /
        // HEVC paths; MJPEG / ProRes are intra-only and ignore it but VT
        // accepts the property unconditionally.
        if let Some(kfd_raw) = params.options.get("keyframe_interval_duration")
            && let Some(kfd) = parse_keyframe_interval_duration(kfd_raw)
        {
            let kfd_val = unsafe { sys::cf_number_f64(vt, kfd) };
            let kfd_key = unsafe { cf_string(vt, "MaxKeyFrameIntervalDuration") };
            unsafe {
                (vt.vt_session_set_property)(session, kfd_key, kfd_val);
                (vt.cf_release)(kfd_key);
                (vt.cf_release)(kfd_val);
            }
        }

        // ExpectedFrameRate — `options["expected_frame_rate"]` (Float64
        // fps) or, when absent, derived from `params.frame_rate`. Same
        // SDK property as the H.264 / HEVC paths; the MJPEG encoder uses
        // it to budget the rate-controller and the ProRes encoder treats
        // it as a no-op (ProRes is CBR per profile).
        if let Some(efr) = resolve_expected_frame_rate(params) {
            let efr_val = unsafe { sys::cf_number_f64(vt, efr) };
            let efr_key = unsafe { cf_string(vt, "ExpectedFrameRate") };
            unsafe {
                (vt.vt_session_set_property)(session, efr_key, efr_val);
                (vt.cf_release)(efr_key);
                (vt.cf_release)(efr_val);
            }
        }

        // DataRateLimits — `options["data_rate_limits"]` parsed as a
        // comma-separated list of `bytes:seconds` pairs (1–2 segments).
        // Same SDK property as the H.264 / HEVC paths in `encoder.rs`;
        // MJPEG honours the hard cap on its rate-controlled output and
        // ProRes ignores it (ProRes is fixed-CBR per profile). The
        // plumbing is uniform across all encoder paths to keep the
        // bridge surface minimal.
        if let Some(drl_raw) = params.options.get("data_rate_limits")
            && let Some(segments) = parse_data_rate_limits(drl_raw)
        {
            let mut elements: Vec<sys::CFTypeRef> = Vec::with_capacity(segments.len() * 2);
            for seg in &segments {
                elements.push(unsafe { cf_number_i32(vt, seg.bytes) });
                elements.push(unsafe { sys::cf_number_f64(vt, seg.seconds) });
            }
            let arr = unsafe { sys::cf_array(vt, &elements) };
            let drl_key = unsafe { cf_string(vt, "DataRateLimits") };
            unsafe {
                (vt.vt_session_set_property)(session, drl_key, arr);
                (vt.cf_release)(drl_key);
                (vt.cf_release)(arr);
                for e in elements {
                    (vt.cf_release)(e);
                }
            }
        }

        // ConstantBitRate — `options["constant_bit_rate"]` (CFNumber
        // bits-per-second, macOS 13.0+). Same SDK property as the
        // H.264 / HEVC paths; MJPEG accepts CBR on macOS 13+ where the
        // encoder supports it (and falls back to its default rate
        // controller otherwise via the non-fatal failure path); ProRes
        // returns `kVTPropertyNotSupportedErr` since the profile dictates
        // its CBR target. Failure is non-fatal, matching every other
        // knob in this list.
        if let Some(cbr_raw) = params.options.get("constant_bit_rate")
            && let Some(cbr) = parse_constant_bit_rate(cbr_raw)
        {
            let cbr_val = unsafe { cf_number_i32(vt, cbr) };
            let cbr_key = unsafe { cf_string(vt, "ConstantBitRate") };
            unsafe {
                (vt.vt_session_set_property)(session, cbr_key, cbr_val);
                (vt.cf_release)(cbr_key);
                (vt.cf_release)(cbr_val);
            }
        }

        // Prepare (non-fatal on older macOS).
        let _ = unsafe { (vt.vt_comp_prepare)(session) };

        let mut output_params = CodecParameters::video(CodecId::new(codec_id));
        output_params.width = Some(width as u32);
        output_params.height = Some(height as u32);
        output_params.pixel_format = params.pixel_format.or(Some(PixelFormat::Yuv420P));
        output_params.color_signal = params.color_signal;
        output_params.frame_rate = params.frame_rate;
        output_params.bit_rate = params.bit_rate;

        Ok(Box::new(BlobEncoder {
            codec_id: CodecId::new(codec_id),
            session,
            state,
            output_queue: VecDeque::new(),
            output_params,
            pts_counter: 0,
            width,
            height,
            input_format,
            frame_duration_us: frame_duration_us(params),
        }))
    }

    /// Convert an I420 `VideoFrame` → biplanar NV12 `CVPixelBuffer` via
    /// the shared converter in `encoder.rs` (one release-callback path
    /// for all four VT encoders).
    fn frame_to_pixel_buffer(
        &self,
        vt: &sys::Vtable,
        frame: &VideoFrame,
    ) -> Result<sys::CVPixelBufferRef> {
        i420_to_nv12_pixel_buffer(vt, frame, self.width, self.height, self.input_format)
    }
}

impl Drop for BlobEncoder {
    fn drop(&mut self) {
        if self.session.is_null() {
            return;
        }
        if let Ok(vt) = sys::vtable() {
            // Per VTCompressionSession.h: invalidate to tear the session
            // down, then CFRelease the object reference — sessions are CF
            // objects and invalidating alone leaks them.
            unsafe {
                // Pending frames call back: let them do so while the
                // state they write to is there (see `VtEncoder::drop`).
                (vt.vt_comp_complete)(self.session, CMTime::invalid());
                (vt.vt_comp_invalidate)(self.session);
                (vt.cf_release)(self.session);
            }
            // Balance the `Arc::into_raw(Arc::clone(&state))` handed to
            // `VTCompressionSessionCreate` as the callback refcon (see
            // `VtEncoder::drop` for the reasoning).
            let _ = unsafe { Arc::from_raw(Arc::as_ptr(&self.state)) };
        }
    }
}

impl Encoder for BlobEncoder {
    fn codec_id(&self) -> &CodecId {
        &self.codec_id
    }

    fn output_params(&self) -> &CodecParameters {
        &self.output_params
    }

    fn send_frame(&mut self, frame: &Frame) -> Result<()> {
        let vf = match frame {
            Frame::Video(v) => v,
            _ => return Err(Error::invalid("expected Video frame")),
        };

        let pts = vf
            .pts
            .unwrap_or_else(|| frame_time(self.pts_counter, self.frame_duration_us));
        self.pts_counter += 1;

        let vt = sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;
        let pixel_buf = self.frame_to_pixel_buffer(vt, vf)?;

        let pts_time = CMTime::make(pts, TICKS_PER_SECOND);
        // Frame duration from the caller's cadence; nominal 1/30 s when
        // no frame rate is known.
        let dur_time = match self.frame_duration_us {
            Some(us) => CMTime::make(us, TICKS_PER_SECOND),
            None => CMTime::make(1, 30),
        };

        let status = unsafe {
            (vt.vt_comp_encode)(
                self.session,
                pixel_buf,
                pts_time,
                dur_time,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            )
        };
        unsafe { (vt.cf_release)(pixel_buf) };
        if status != K_OS_STATUS_NO_ERROR {
            return Err(vt_error("VTCompressionSessionEncodeFrame", status));
        }

        let complete_status =
            unsafe { (vt.vt_comp_complete)(self.session, CMTime::make(i64::MAX, 1)) };
        if complete_status != K_OS_STATUS_NO_ERROR {
            return Err(vt_error(
                "VTCompressionSessionCompleteFrames",
                complete_status,
            ));
        }

        let mut guard = self
            .state
            .lock()
            .map_err(|_| Error::other("lock poisoned"))?;
        if let Some(e) = guard.error.take() {
            return Err(Error::other(e));
        }
        while let Some(encoded) = guard.packets.pop_front() {
            self.output_queue
                .push_back(encoded.into_packet(self.frame_duration_us));
        }
        Ok(())
    }

    fn receive_packet(&mut self) -> Result<Packet> {
        if let Some(pkt) = self.output_queue.pop_front() {
            return Ok(pkt);
        }
        Err(Error::NeedMore)
    }

    fn flush(&mut self) -> Result<()> {
        if self.session.is_null() {
            return Ok(());
        }
        let vt = sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;
        let status = unsafe { (vt.vt_comp_complete)(self.session, CMTime::make(i64::MAX, 1)) };
        if status != K_OS_STATUS_NO_ERROR {
            return Err(vt_error(
                "VTCompressionSessionCompleteFrames (flush)",
                status,
            ));
        }
        let mut guard = self
            .state
            .lock()
            .map_err(|_| Error::other("lock poisoned"))?;
        while let Some(encoded) = guard.packets.pop_front() {
            self.output_queue
                .push_back(encoded.into_packet(self.frame_duration_us));
        }
        Ok(())
    }
}

// ─────────────────────────── Codec-type constants ────────────────────────────

/// kCMVideoCodecType_JPEG = 'jpeg' (0x6A706567).
pub const K_CM_VIDEO_CODEC_TYPE_JPEG: u32 = 0x6A706567;
/// kCMVideoCodecType_AppleProRes422 = 'apcn' (0x6170636E).
pub const K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422: u32 = 0x6170636E;
/// kCMVideoCodecType_AppleProRes422HQ = 'apch' (0x61706368).
pub const K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_HQ: u32 = 0x61706368;
/// kCMVideoCodecType_AppleProRes422LT = 'apcs' (0x61706373).
pub const K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_LT: u32 = 0x61706373;
/// kCMVideoCodecType_AppleProRes422Proxy = 'apco' (0x6170636F).
pub const K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_PROXY: u32 = 0x6170636F;
/// kCMVideoCodecType_AppleProRes4444 = 'ap4h' (0x61703468).
pub const K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_4444: u32 = 0x61703468;
/// kCMVideoCodecType_AppleProRes4444XQ = 'ap4x' (0x61703478).
pub const K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_4444_XQ: u32 = 0x61703478;
/// kCMVideoCodecType_MPEG2Video = 'mp2v' (0x6D703276).
pub const K_CM_VIDEO_CODEC_TYPE_MPEG2_VIDEO: u32 = 0x6D703276;
/// kCMVideoCodecType_VP9 = 'vp09' (0x76703039). Documented in Apple's
/// CoreMedia headers; hardware decode lands on M1+ Apple Silicon, with
/// software fallback on Intel Macs that lack the dedicated VP9 IP.
/// Decode-only (VideoToolbox exposes no VP9 compression session).
pub const K_CM_VIDEO_CODEC_TYPE_VP9: u32 = sys::K_CM_VIDEO_CODEC_TYPE_VP9;
/// kCMVideoCodecType_MPEG4Video = 'mp4v' (0x6D703476). Documented in
/// Apple's CoreMedia headers; this is MPEG-4 Part 2 (Visual / ASP / SP),
/// distinct from MPEG-4 Part 10 (H.264 — `'avc1'`). Decode-only here:
/// VideoToolbox exposes an MPEG-4 Part 2 *decoder* (used historically for
/// DivX / Xvid playback) but no MPEG-4 Part 2 compression session, so the
/// crate registers only a decoder.
pub const K_CM_VIDEO_CODEC_TYPE_MPEG4_VIDEO: u32 = 0x6D703476;
/// kCMVideoCodecType_AV1 = 'av01' (0x61763031). Documented in Apple's
/// CoreMedia headers as the AV1 codec-type identifier (matches the
/// `av01` sample-entry fourcc defined by the AV1 ISOBMFF mapping at
/// `docs/container/mpeg4/av1-isobmff/`). Hardware decode is gated to
/// Apple Silicon M3+ chips; on older hardware VideoToolbox falls back
/// to its internal software AV1 decoder where available, and returns a
/// non-zero `OSStatus` at session creation when it isn't (the
/// registry's SW fallback to `oxideav-av1` covers that case).
/// **Decode-only here** — round 8 wires the decoder; an encoder
/// factory is a future-round item (VT exposes a `'av01'` *compression*
/// session on macOS 14+ for hosts with the M3+ hardware encoder, but
/// the encode path needs its own callback/pixel-buffer wiring).
pub const K_CM_VIDEO_CODEC_TYPE_AV1: u32 = sys::K_CM_VIDEO_CODEC_TYPE_AV1;
/// kCMVideoCodecType_VVC = 'vvc1' (0x76_76_63_31). Per Apple's
/// CoreMedia headers and ISO/IEC 14496-15 §11.x (the VVC sample-entry
/// fourcc for in-band parameter sets). VideoToolbox first exposes a VVC
/// *decoder* on macOS 26+ (Apple Silicon M3+ for hardware decode);
/// older OS versions either fall back to a VT-internal software path
/// where available or return a non-zero `OSStatus` at session creation
/// (the registry's SW fallback to the pure-Rust `oxideav-h266` decoder
/// covers that case). VVC compression sessions are not yet exposed by
/// VideoToolbox at the time of this round, so the crate registers
/// decode-only.
pub const K_CM_VIDEO_CODEC_TYPE_VVC: u32 = 0x7676_6331;

// ─────────────────────────── Public factories ────────────────────────────────

pub fn make_jpeg_decoder(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
    BlobDecoder::make("mjpeg", K_CM_VIDEO_CODEC_TYPE_JPEG, params)
}

pub fn make_jpeg_encoder(params: &CodecParameters) -> Result<Box<dyn Encoder>> {
    BlobEncoder::make("mjpeg", K_CM_VIDEO_CODEC_TYPE_JPEG, params)
}

pub fn make_prores_decoder(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
    // The flavour comes from the container's sample-entry fourcc in
    // `CodecParameters::tag` (`apco` / `apcs` / `apcn` / `apch` / `ap4h` /
    // `ap4x`), defaulting to ProRes 422. It drives the format description
    // VideoToolbox decodes under *and* the default output label: the
    // 4444 flavours are 12-bit 4:4:4 and come out as `Yuv444P16Le` when
    // the container declares no layout, the 422 flavours as `Yuv422P10Le`.
    let codec_type = prores_codec_type_for_tag(params.tag.as_ref())
        .unwrap_or(K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422);
    BlobDecoder::make("prores", codec_type, params)
}

pub fn make_prores_encoder(params: &CodecParameters) -> Result<Box<dyn Encoder>> {
    // Profile selection: caller picks a flavour by setting
    // `CodecParameters::tag = Some(CodecTag::fourcc(b"apch"))` (HQ),
    // `"apco"` (Proxy), `"apcs"` (LT), `"apcn"` (422), `"ap4h"` (4444),
    // or `"ap4x"` (4444 XQ). Unset / unrecognised fourccs default to
    // ProRes 422 (`'apcn'`) — the most common deliverable. The format
    // description's codec-type drives VT's internal flavour selection;
    // pure-bitrate knobs do not apply (each ProRes profile is fixed-CBR).
    let codec_type = prores_codec_type_for_tag(params.tag.as_ref())
        .unwrap_or(K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422);
    BlobEncoder::make("prores", codec_type, params)
}

/// Map a `CodecTag::Fourcc` to the matching `kCMVideoCodecType_AppleProRes*`
/// constant. Returns `None` when the tag isn't a ProRes fourcc (the caller
/// then falls back to the default ProRes 422 codec type).
pub fn prores_codec_type_for_tag(tag: Option<&oxideav_core::CodecTag>) -> Option<u32> {
    let fcc = match tag? {
        oxideav_core::CodecTag::Fourcc(f) => f,
        _ => return None,
    };
    // CodecTag::fourcc() upper-cases ASCII letters at construction, so we
    // match upper-case bytes here. The Apple constants themselves are the
    // historical lower-case-ish fourccs (`'apcn'` etc.) — they are decoded
    // through the equality of the four BE bytes either way.
    match fcc {
        b"APCO" => Some(K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_PROXY),
        b"APCS" => Some(K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_LT),
        b"APCN" => Some(K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422),
        b"APCH" => Some(K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_HQ),
        b"AP4H" => Some(K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_4444),
        b"AP4X" => Some(K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_4444_XQ),
        _ => None,
    }
}

/// MPEG-2 video decoder via VideoToolbox.
///
/// Decode-only: VideoToolbox exposes a hardware/SW MPEG-2 *decoder*
/// (`kCMVideoCodecType_MPEG2Video`) but no MPEG-2 encoder, so there is no
/// matching `make_mpeg2_encoder`. Input is an MPEG-2 elementary stream;
/// the `FrameSplit::Mpeg2Es` framer carves it into per-picture access units
/// before handing each to a `VTDecompressionSession`.
pub fn make_mpeg2_decoder(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
    BlobDecoder::make_with_framer(
        "mpeg2video",
        K_CM_VIDEO_CODEC_TYPE_MPEG2_VIDEO,
        FrameSplit::Mpeg2Es,
        params,
    )
}

/// VP9 video decoder via VideoToolbox.
///
/// Decode-only: VideoToolbox exposes a VP9 *decoder*
/// (`kCMVideoCodecType_VP9` = `'vp09'`) but no VP9 compression session,
/// so there is no matching `make_vp9_encoder`. VideoToolbox offers its VP9
/// decoder only to processes that asked for it; the session path makes
/// that request first ([`crate::sys::ensure_supplemental_decoder`]).
/// Hosts without a VP9 decoder return a non-zero `OSStatus` at session
/// creation (in which case the registry retries the next-priority impl,
/// typically the pure-Rust VP9 decoder).
///
/// The session is created from a `vpcC` configuration record built from
/// the first key frame's header ([`build_vp9_config_record`]).
///
/// Framing: VP9 has no Annex-B / picture-start-code mechanism — frames are
/// container-framed (IVF / Matroska / MP4), so each demuxed `Packet` is
/// already exactly one VP9 superframe / frame and goes through unchanged.
/// `FrameSplit::Whole` is therefore correct here.
pub fn make_vp9_decoder(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
    BlobDecoder::make("vp9", K_CM_VIDEO_CODEC_TYPE_VP9, params)
}

/// MPEG-4 Part 2 (Visual / ASP / SP) video decoder via VideoToolbox.
///
/// Decode-only: VideoToolbox exposes an MPEG-4 Part 2 *decoder*
/// (`kCMVideoCodecType_MPEG4Video` = `'mp4v'`) — historically used for
/// DivX / Xvid playback on macOS — but no MPEG-4 Part 2 compression
/// session, so there is no matching `make_mpeg4_part_two_encoder`.
///
/// Input is an MPEG-4 Part 2 elementary stream (no container framing). The
/// `FrameSplit::Mpeg4PartTwoEs` framer splits the buffer on VOP start codes
/// (`00 00 01 B6`) into per-VOP access units, attaching any leading VOS /
/// Visual Object / VO / VOL / GOV headers to the first VOP so the embedded
/// VOL travels with it.
///
/// Codec id: `CodecId::new("mpeg4video")` (matching the workspace's MPEG-4
/// Part 2 software codec). Note this is **not** H.264 — H.264 is MPEG-4
/// Part 10 and uses `kCMVideoCodecType_H264` (`'avc1'`).
///
/// ## VOL→ESDS extension-atom path (round 7)
///
/// VideoToolbox's MPEG-4 Part 2 decoder enforces that the VOL configuration
/// be supplied via the format description extensions (the ESDS
/// `DecoderSpecificInfo` / `kCMFormatDescriptionExtension_*` keys), *not*
/// extracted from the elementary stream as it would be for MPEG-2. The
/// round-7 path closes that gap: on the first packet, `BlobDecoder` calls
/// [`extract_mpeg4_part_two_vol`] to harvest the configuration prefix
/// (everything from offset 0 up to but not including the first VOP start
/// code `00 00 01 B6`), wraps the bytes in a complete ESDS descriptor via
/// [`build_mpeg4_part_two_esds`], and supplies the resulting blob to
/// `CMVideoFormatDescriptionCreate` under the
/// `SampleDescriptionExtensionAtoms` → `"esds"` key.
///
/// On hosts where the bitstream prefix alone would have been sufficient,
/// the extra extension atom is harmless. On hosts that require the ESDS
/// shape, this is the difference between hardware decode and a
/// `kVTVideoDecoderBadDataErr` fallback to the pure-Rust impl.
///
/// If the first packet has no configuration prefix to extract (e.g. a VOP
/// start code at offset 0, or no VOP start code at all), the extractor
/// returns `None` and the decoder reverts to the round-6 plain
/// `(codec_type, width, height)` path. The pure-Rust MPEG-4 Part 2 decoder
/// remains in the registry as a lower-priority fallback for any host
/// where session creation still fails.
pub fn make_mpeg4_part_two_decoder(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
    BlobDecoder::make_with_framer(
        "mpeg4video",
        K_CM_VIDEO_CODEC_TYPE_MPEG4_VIDEO,
        FrameSplit::Mpeg4PartTwoEs,
        params,
    )
}

/// AV1 video decoder via VideoToolbox.
///
/// Decode-only here: VideoToolbox exposes an AV1 *decoder*
/// (`kCMVideoCodecType_AV1` = `'av01'`) on macOS 11+, with hardware
/// acceleration gated to Apple Silicon M3+ chips. On older hardware
/// (Intel Macs, M1 / M2) VideoToolbox falls back to its internal
/// software AV1 path on macOS versions where that path exists, or
/// returns a non-zero `OSStatus` at session creation otherwise. The
/// registry's SW fallback to the pure-Rust `oxideav-av1` decoder
/// covers the latter case.
///
/// ## Framing
///
/// AV1 access units are container-framed in IVF / Matroska / MP4 /
/// WebM / RTP. Each `Packet` carries one AV1 temporal unit (one or
/// more OBUs that together compose a single decoded frame) end-to-end,
/// so `FrameSplit::Whole` is correct here — there is no in-codec
/// access-unit splitter analogous to MPEG-2's or MPEG-4 Part 2's start
/// code carve. (AV1 OBUs do have `obu_size` fields, but the demuxer
/// has already produced exactly one temporal unit per `Packet`.)
///
/// ## Configuration record (av1C) — round 10 path
///
/// AV1 in MP4 / Matroska / WebM carries an `av1C` configuration record
/// (per the AV1 ISO Base Media File Format Binding Specification §2.3)
/// whose body is the `AV1CodecConfigurationRecord` — a 4-byte fixed
/// header (`marker`, `version`, `seq_profile`, `seq_level_idx_0`,
/// `seq_tier_0`, colour-config flags, `initial_presentation_delay_*`)
/// followed by a `configOBUs[]` field that SHALL contain at most one
/// Sequence Header OBU as the first OBU.
///
/// On hosts where VT requires the Sequence Header out-of-band, supplying
/// the av1C blob via `kCMFormatDescriptionExtension_SampleDescription`
/// `ExtensionAtoms = { "av1C": CFData }` is the same pattern wired in
/// round 7 for MPEG-4 Part 2's ESDS. The round-10 path closes that gap:
/// on the first packet, [`BlobDecoder`] calls
/// [`extract_av1_sequence_header_obu`] to harvest the OBU, builds the
/// av1C record via [`build_av1c_config_record`] (with the bit-fields
/// parsed by [`parse_av1_seq_header_fields`]; the OBU itself is included
/// verbatim in `configOBUs`), and supplies the blob to
/// `CMVideoFormatDescriptionCreate`.
///
/// If the first packet has no Sequence Header OBU (e.g. mid-stream
/// random-access entry where the decoder context already exists) the
/// extractor returns `None` and the decoder reverts to the round-8 plain
/// `(codec_type, width, height)` path. The pure-Rust `oxideav-av1`
/// decoder remains in the registry as a lower-priority fallback for any
/// host where session creation still fails.
///
/// ## Codec id
///
/// `CodecId::new("av1")`, matching the workspace's pure-Rust `oxideav-av1`
/// codec id.
pub fn make_av1_decoder(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
    BlobDecoder::make_with_framer(
        "av1",
        K_CM_VIDEO_CODEC_TYPE_AV1,
        FrameSplit::Av1Whole,
        params,
    )
}

/// VVC (H.266) video decoder via VideoToolbox.
///
/// Decode-only: VideoToolbox first exposes a VVC *decoder*
/// (`kCMVideoCodecType_VVC` = `'vvc1'`) on macOS 26+ for Apple Silicon
/// M3+ hardware, with VT-internal software fallback on older OS versions
/// where it exists; no VVC compression session is exposed at the time of
/// this round, so there is no matching `make_vvc_encoder`.
///
/// ## Framing, parameter sets, display order
///
/// VVC is a NAL-unit codec like H.264 and HEVC, and shares their decoder
/// (see [`crate::decoder`]): packets are Annex B or length-prefixed,
/// pictures come out in the order of their `PicOrderCntVal`, and samples
/// are handed over with 4-byte lengths, the size the configuration
/// record announces.
///
/// ## Configuration record (vvcC) — extension-atom path
///
/// CoreMedia has no "create from VVC parameter sets", so the format
/// description gets a `vvcC` atom, the same pattern as the `esds` of
/// MPEG-4 Part 2 and the `av1C` of AV1. It is the container's own record
/// (`CodecParameters::extradata`, ISO/IEC 14496-15 §11.2.4.2) as long as
/// the stream keeps its parameter sets, and one built from the sets with
/// [`build_vvc_decoder_config_record`] (`ptl_present_flag = 0` form)
/// otherwise.
///
/// The pure-Rust `oxideav-h266` decoder remains in the registry as a
/// lower-priority fallback for any host where session creation fails.
///
/// ## Codec id
///
/// `CodecId::new("h266")`, matching the workspace's pure-Rust
/// `oxideav-h266` codec id.
pub fn make_vvc_decoder(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
    crate::decoder::make_vvc(params)
}

#[cfg(test)]
mod tests {
    use super::{
        Av1SeqHeaderFields, VVC_NUT_AUD, VVC_NUT_DCI, VVC_NUT_IDR_W_RADL, VVC_NUT_OPI, VVC_NUT_PH,
        VVC_NUT_PPS, VVC_NUT_PREFIX_APS, VVC_NUT_SPS, VVC_NUT_TRAIL, VVC_NUT_VPS,
        build_av1c_config_record, build_mpeg4_part_two_esds, build_vvc_decoder_config_record,
        extract_av1_sequence_header_obu, extract_mpeg4_part_two_vol, extract_vvc_config_prefix,
        extract_vvc_nals_of_type, parse_av1_seq_header_fields, split_mpeg2_access_units,
        split_mpeg4_part_two_access_units, split_vvc_access_units, split_vvc_nal_units,
        vvc_is_vcl_nut, vvc_nal_unit_type,
    };

    #[test]
    fn mpeg2_field_pictures_pair_up() {
        use super::{FieldPicture, FrameSplit::*};
        // temporal_reference, picture_structure.
        let unit = |tr: u16, structure: u8| {
            let mut u = vec![0, 0, 1, 0, (tr >> 2) as u8, (tr << 6) as u8 | 0x08, 0];
            u.extend([0, 0, 1, 0xB5, 0x8F, 0xFF, 0xF0 | structure, 0]);
            u
        };
        let field = |tr, structure| FieldPicture::of(Mpeg2Es, &unit(tr, structure));
        assert_eq!(field(5, 3), None, "a frame picture");
        assert_eq!(FieldPicture::of(Mpeg4PartTwoEs, &unit(5, 1)), None);
        let (top, bottom) = (field(261, 1).unwrap(), field(261, 2).unwrap());
        assert!((!top.bottom, bottom.bottom) == (true, true));
        assert!(top.is_completed_by(bottom) && bottom.is_completed_by(top));
        assert!(!top.is_completed_by(top));
        assert!(!top.is_completed_by(field(5, 2).unwrap()));
        // The sequence extension before the picture is not mistaken for
        // the picture's own.
        let sequence = [0, 0, 1, 0xB3, 0, 0, 0, 1, 0xB5, 0x14, 0x8A, 0x00];
        let with_header = [&sequence[..], &unit(5, 2)].concat();
        assert!(FieldPicture::of(Mpeg2Es, &with_header).unwrap().bottom);
    }

    /// The time code of a Group of VOP header is not configuration: two
    /// key frames with the same VOL describe the same stream.
    #[test]
    fn mpeg4_stream_headers_end_at_the_group_of_vop() {
        use super::{carries_mpeg4_vol, mpeg4_stream_headers};
        let vol: &[u8] = &[0, 0, 1, 0xB0, 1, 0, 0, 1, 0x20, 0xC4, 0, 0, 1, 0xB2, 0x4C];
        for gov in [&[0u8, 0, 1, 0xB3, 0x00][..], &[0, 0, 1, 0xB3, 0x10], &[]] {
            assert_eq!(mpeg4_stream_headers(&cat(&[vol, gov])), vol);
        }
        assert!(carries_mpeg4_vol(vol));
        assert!(!carries_mpeg4_vol(&[0, 0, 1, 0xB3, 0x00]));
    }

    // Start codes: B3 = sequence header, B8 = GOP, 00 = picture, B5 = ext.
    const SEQ: &[u8] = &[0x00, 0x00, 0x01, 0xB3, 0xAA];
    const GOP: &[u8] = &[0x00, 0x00, 0x01, 0xB8, 0xBB];
    const PIC: &[u8] = &[0x00, 0x00, 0x01, 0x00, 0xCC];
    const SLICE: &[u8] = &[0x00, 0x00, 0x01, 0x01, 0xDD];

    fn cat(parts: &[&[u8]]) -> Vec<u8> {
        parts.iter().flat_map(|p| p.iter().copied()).collect()
    }

    #[test]
    fn single_picture_with_seq_header() {
        // SEQ + PIC + SLICE → one access unit covering the whole buffer.
        let buf = cat(&[SEQ, PIC, SLICE]);
        let units = split_mpeg2_access_units(&buf);
        assert_eq!(units.len(), 1);
        assert_eq!(units[0], &buf[..]);
    }

    #[test]
    fn two_pictures_first_keeps_headers() {
        // SEQ + GOP + PIC1 + SLICE + PIC2 + SLICE → two access units; the
        // first inherits the leading sequence/GOP headers, the second starts
        // at its own picture start code.
        let pic1 = cat(&[SEQ, GOP, PIC, SLICE]);
        let pic2 = cat(&[PIC, SLICE]);
        let buf = cat(&[&pic1, &pic2]);
        let units = split_mpeg2_access_units(&buf);
        assert_eq!(units.len(), 2);
        assert_eq!(units[0], &pic1[..]);
        assert_eq!(units[1], &pic2[..]);
    }

    #[test]
    fn sequence_header_between_pictures_opens_the_next_unit() {
        // PIC1 + SLICE + SEQ + EXT + GOP + PIC2 + SLICE: the repeated
        // sequence header (a size change arrives this way) belongs to the
        // second picture, not the tail of the first.
        const EXT: &[u8] = &[0x00, 0x00, 0x01, 0xB5, 0x14];
        let pic1 = cat(&[SEQ, PIC, SLICE]);
        let pic2 = cat(&[SEQ, EXT, GOP, PIC, EXT, SLICE]);
        let buf = cat(&[&pic1, &pic2]);
        let units = split_mpeg2_access_units(&buf);
        assert_eq!(units, vec![&pic1[..], &pic2[..]]);
    }

    #[test]
    fn no_picture_start_code_returns_whole() {
        // A buffer with only a sequence header (no picture) is handed through
        // intact rather than dropped.
        let buf = cat(&[SEQ]);
        let units = split_mpeg2_access_units(&buf);
        assert_eq!(units.len(), 1);
        assert_eq!(units[0], &buf[..]);
    }

    #[test]
    fn empty_buffer_yields_nothing() {
        assert!(split_mpeg2_access_units(&[]).is_empty());
    }

    // ── MPEG-4 Part 2 splitter ───────────────────────────────────────────────

    // MPEG-4 Part 2 start codes (ISO/IEC 14496-2):
    //   B0 = VOS (Visual Object Sequence), B5 = Visual Object, 01..1F = VO,
    //   20..2F = VOL (Video Object Layer), B3 = GOV (Group of VOP), B6 = VOP,
    //   B2 = user data.
    const VOS: &[u8] = &[0x00, 0x00, 0x01, 0xB0, 0xAA]; // VOS start + profile byte
    const VOB: &[u8] = &[0x00, 0x00, 0x01, 0xB5, 0xBB]; // Visual Object start
    const VOL: &[u8] = &[0x00, 0x00, 0x01, 0x20, 0xCC]; // VOL (one of 20..2F)
    const GOV: &[u8] = &[0x00, 0x00, 0x01, 0xB3, 0xDD]; // GOV start
    const VOP: &[u8] = &[0x00, 0x00, 0x01, 0xB6, 0xEE]; // VOP start
    // VOP payload: MPEG-4 Part 2 VOP data carries no start codes (a
    // `00 00 01 01` there would be a Video Object start, §6.2.1).
    const M4_SLICE: &[u8] = &[0x12, 0x34, 0x56, 0xFF];

    #[test]
    fn mpeg4_single_vop_with_headers() {
        // VOS + VOB + VOL + GOV + VOP + slice → one access unit covering all.
        let buf = cat(&[VOS, VOB, VOL, GOV, VOP, M4_SLICE]);
        let units = split_mpeg4_part_two_access_units(&buf);
        assert_eq!(units.len(), 1);
        assert_eq!(units[0], &buf[..]);
    }

    #[test]
    fn mpeg4_two_vops_first_keeps_headers() {
        // VOS + VOL + VOP1 + slice + VOP2 + slice → two access units; the
        // first inherits the leading VOS / VOL headers.
        let vop1 = cat(&[VOS, VOL, VOP, M4_SLICE]);
        let vop2 = cat(&[VOP, M4_SLICE]);
        let buf = cat(&[&vop1, &vop2]);
        let units = split_mpeg4_part_two_access_units(&buf);
        assert_eq!(units.len(), 2);
        assert_eq!(units[0], &vop1[..]);
        assert_eq!(units[1], &vop2[..]);
    }

    #[test]
    fn mpeg4_vol_between_vops_opens_the_next_unit() {
        let vop1 = cat(&[VOS, VOL, VOP, M4_SLICE]);
        let vop2 = cat(&[VOS, VOB, VOL, GOV, VOP, M4_SLICE]);
        let vop3 = cat(&[VOP, M4_SLICE]);
        let buf = cat(&[&vop1, &vop2, &vop3]);
        let units = split_mpeg4_part_two_access_units(&buf);
        assert_eq!(units, vec![&vop1[..], &vop2[..], &vop3[..]]);
    }

    #[test]
    fn mpeg4_no_vop_start_code_returns_whole() {
        // A buffer with only VOS + VOL (no VOP) is handed through intact.
        let buf = cat(&[VOS, VOL]);
        let units = split_mpeg4_part_two_access_units(&buf);
        assert_eq!(units.len(), 1);
        assert_eq!(units[0], &buf[..]);
    }

    #[test]
    fn mpeg4_empty_buffer_yields_nothing() {
        assert!(split_mpeg4_part_two_access_units(&[]).is_empty());
    }

    #[test]
    fn mpeg4_does_not_confuse_other_start_codes() {
        // GOV (B3) and VOS (B0) are not VOP starts — only B6 is. A buffer
        // with leading GOV+VOS but no VOP must return the whole buffer (no
        // VOP found path), not split mid-stream on the non-VOP codes.
        let buf = cat(&[GOV, VOS, &[0x11, 0x22]]);
        let units = split_mpeg4_part_two_access_units(&buf);
        assert_eq!(units.len(), 1, "non-VOP start codes must not trigger split");
        assert_eq!(units[0], &buf[..]);
    }

    // ── MPEG-4 Part 2 VOL extraction ─────────────────────────────────────────

    #[test]
    fn mpeg4_extract_vol_returns_prefix_before_vop() {
        // VOS + VOL + VOP + slice → VOL extraction returns VOS + VOL only,
        // dropping the VOP and everything after it.
        let prefix = cat(&[VOS, VOL]);
        let buf = cat(&[&prefix, VOP, M4_SLICE]);
        let vol = extract_mpeg4_part_two_vol(&buf).expect("vol present");
        assert_eq!(vol, &prefix[..]);
    }

    #[test]
    fn mpeg4_extract_vol_includes_gov_user_data() {
        // VOS + VOL + GOV + VOP → VOL extraction returns VOS + VOL + GOV.
        let prefix = cat(&[VOS, VOL, GOV]);
        let buf = cat(&[&prefix, VOP, M4_SLICE]);
        let vol = extract_mpeg4_part_two_vol(&buf).expect("vol present");
        assert_eq!(vol, &prefix[..]);
    }

    #[test]
    fn mpeg4_extract_vol_none_when_no_vop() {
        // A buffer with only the headers (no VOP start) has no extraction
        // boundary — return None and let the caller skip the ESDS path.
        let buf = cat(&[VOS, VOL]);
        assert!(extract_mpeg4_part_two_vol(&buf).is_none());
    }

    #[test]
    fn mpeg4_extract_vol_none_when_starts_with_vop() {
        // A buffer that opens with a VOP start code has no preceding
        // configuration to extract.
        let buf = cat(&[VOP, M4_SLICE]);
        assert!(extract_mpeg4_part_two_vol(&buf).is_none());
    }

    #[test]
    fn mpeg4_extract_vol_empty_buffer() {
        assert!(extract_mpeg4_part_two_vol(&[]).is_none());
    }

    // ── MPEG-4 Part 2 ESDS construction ──────────────────────────────────────

    /// Decode the 4-byte BER length form `build_mpeg4_part_two_esds` always
    /// emits (always 4 bytes for stable parsing).
    fn read_ber_length_4(buf: &[u8]) -> u32 {
        let mut v = 0u32;
        for b in &buf[..4] {
            v = (v << 7) | (b & 0x7F) as u32;
        }
        v
    }

    #[test]
    fn esds_has_full_box_header() {
        // 4-byte version/flags prefix = 0.
        let esds = build_mpeg4_part_two_esds(&[0xAA, 0xBB]);
        assert!(esds.len() >= 4);
        assert_eq!(&esds[..4], &[0, 0, 0, 0]);
    }

    #[test]
    fn esds_es_descriptor_tag_0x03() {
        // Byte 4 (right after the FullBox header) is the ES_Descriptor tag.
        let esds = build_mpeg4_part_two_esds(&[0xAA]);
        assert_eq!(esds[4], 0x03);
        // Bytes 5..9 are the BER length; bytes 9..12 are ES_ID(2) + flags(1)
        // (all zero in our build).
        assert_eq!(&esds[9..12], &[0, 0, 0]);
    }

    #[test]
    fn esds_decoder_config_descriptor_tag_and_oti() {
        // After the ES_Descriptor's 3-byte ES_ID+flags, the next descriptor
        // is the DecoderConfigDescriptor (tag 0x04). Then 1 byte ObjectType
        // (0x20 = MPEG-4 Visual) and 1 byte streamType<<2|upStream|reserved
        // = (4<<2)|0|1 = 0x11.
        let esds = build_mpeg4_part_two_esds(&[0xAA]);
        // FullBox(4) + ESD tag(1) + ESD len(4) + ES_ID+flags(3) = 12
        let dcd_tag_pos =
            4 /* FullBox */ + 1 /* ESD tag */ + 4 /* ESD len */ + 3 /* ES_ID+flags */;
        assert_eq!(esds[dcd_tag_pos], 0x04);
        let dcd_len_pos = dcd_tag_pos + 1;
        let _dcd_len = read_ber_length_4(&esds[dcd_len_pos..dcd_len_pos + 4]);
        let oti_pos = dcd_len_pos + 4;
        assert_eq!(esds[oti_pos], 0x20, "ObjectTypeIndication = MPEG-4 Visual");
        assert_eq!(
            esds[oti_pos + 1],
            0x11,
            "streamType=VisualStream + reserved bit"
        );
    }

    #[test]
    fn esds_decoder_specific_info_carries_vol() {
        // Inside DecoderConfigDescriptor at the 13-byte fixed header offset,
        // the DecoderSpecificInfo (tag 0x05) contains the VOL bytes verbatim.
        let vol: &[u8] = &[0x00, 0x00, 0x01, 0x20, 0xAA, 0xBB, 0xCC];
        let esds = build_mpeg4_part_two_esds(vol);
        let dsi_tag_pos =
            4 /* FullBox */ + 1 /* ESD tag */ + 4 /* ESD len */ + 3 /* ES_ID+flags */
            + 1 /* DCD tag */ + 4 /* DCD len */ + 13 /* DCD fixed */;
        assert_eq!(esds[dsi_tag_pos], 0x05, "DecoderSpecificInfo tag");
        let dsi_len = read_ber_length_4(&esds[dsi_tag_pos + 1..dsi_tag_pos + 5]);
        assert_eq!(dsi_len as usize, vol.len());
        let dsi_payload_pos = dsi_tag_pos + 5;
        assert_eq!(&esds[dsi_payload_pos..dsi_payload_pos + vol.len()], vol);
    }

    #[test]
    fn esds_sl_config_descriptor_predefined_2() {
        // The SLConfigDescriptor (tag 0x06) sits after the DCD; its 1-byte
        // payload is `predefined = 2` (mp4 file SL config).
        let esds = build_mpeg4_part_two_esds(&[0xAA]);
        // SLC sits at the end; find tag 0x06 from the back.
        let slc_pos = esds
            .iter()
            .rposition(|&b| b == 0x06)
            .expect("SLConfigDescriptor tag present");
        let slc_payload = esds[slc_pos + 5];
        assert_eq!(slc_payload, 0x02);
    }

    // ── AV1 codec-type identifier ────────────────────────────────────────────

    #[test]
    fn picture_kinds_of_mpeg_units() {
        use super::{FrameSplit, PictureKind as K, is_mpeg4_intra, picture_kind};
        // temporal_reference 0, then picture_coding_type 1 / 2 / 3.
        for (byte, kind) in [
            (0x08, K::Reference),
            (0x10, K::Reference),
            (0x18, K::Bidirectional),
        ] {
            let unit = [0, 0, 1, 0xB3, 0x12, 0, 0, 1, 0x00, 0x00, byte, 0xFF];
            assert_eq!(picture_kind(FrameSplit::Mpeg2Es, &unit), Some(kind));
        }
        assert_eq!(picture_kind(FrameSplit::Mpeg2Es, &[0, 0, 1, 0]), None);
        assert_eq!(picture_kind(FrameSplit::Whole, &[0, 0, 1, 0, 0, 8]), None);
        for (byte, intra) in [(0x00, true), (0x40, false), (0x80, false)] {
            let unit = [0, 0, 1, 0xB6, byte];
            assert_eq!(is_mpeg4_intra(&unit), intra);
            assert_eq!(picture_kind(FrameSplit::Mpeg4PartTwoEs, &unit), None);
        }
    }

    /// `kCMVideoCodecType_AV1` must match the four-character code `'av01'`
    /// (the same fourcc carried in the AV1 ISOBMFF `av01` sample entry).
    /// The constant is `0x61763031` = `b'a' b'v' b'0' b'1'`.
    #[test]
    fn av1_codec_type_is_av01_fourcc() {
        let expected = u32::from_be_bytes(*b"av01");
        assert_eq!(super::K_CM_VIDEO_CODEC_TYPE_AV1, expected);
        assert_eq!(super::K_CM_VIDEO_CODEC_TYPE_AV1, 0x6176_3031);
    }

    // ── ProRes profile selection (round 9) ────────────────────────────────

    /// Every ProRes codec-type constant must equal its documented fourcc.
    /// `'apco'` = ProRes Proxy, `'apcs'` = LT, `'apcn'` = 422,
    /// `'apch'` = HQ, `'ap4h'` = 4444, `'ap4x'` = 4444 XQ.
    #[test]
    fn prores_codec_type_constants_match_fourcc() {
        assert_eq!(
            super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_PROXY,
            u32::from_be_bytes(*b"apco")
        );
        assert_eq!(
            super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_LT,
            u32::from_be_bytes(*b"apcs")
        );
        assert_eq!(
            super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422,
            u32::from_be_bytes(*b"apcn")
        );
        assert_eq!(
            super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_HQ,
            u32::from_be_bytes(*b"apch")
        );
        assert_eq!(
            super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_4444,
            u32::from_be_bytes(*b"ap4h")
        );
        assert_eq!(
            super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_4444_XQ,
            u32::from_be_bytes(*b"ap4x")
        );
    }

    /// `prores_codec_type_for_tag` must dispatch every ProRes fourcc to
    /// the matching `kCMVideoCodecType_AppleProRes*` constant.
    #[test]
    fn prores_tag_dispatch_each_fourcc() {
        use oxideav_core::CodecTag;
        for (tag_bytes, expected) in [
            (b"apco", super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_PROXY),
            (b"apcs", super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_LT),
            (b"apcn", super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422),
            (b"apch", super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_422_HQ),
            (b"ap4h", super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_4444),
            (b"ap4x", super::K_CM_VIDEO_CODEC_TYPE_APPLE_PRORES_4444_XQ),
        ] {
            let tag = CodecTag::fourcc(tag_bytes);
            let got = super::prores_codec_type_for_tag(Some(&tag));
            assert_eq!(
                got,
                Some(expected),
                "tag {:?} → expected codec type 0x{expected:08x}",
                std::str::from_utf8(tag_bytes).unwrap()
            );
        }
    }

    /// Unknown / non-fourcc tags must return `None` so the factory falls
    /// back to its default (ProRes 422).
    #[test]
    fn prores_tag_dispatch_falls_back_on_unknown() {
        use oxideav_core::CodecTag;
        assert_eq!(super::prores_codec_type_for_tag(None), None);
        // Non-ProRes fourcc.
        let xvid = CodecTag::fourcc(b"xvid");
        assert_eq!(super::prores_codec_type_for_tag(Some(&xvid)), None);
        // Non-fourcc tag variant.
        let mkv = CodecTag::matroska("V_PRORES");
        assert_eq!(super::prores_codec_type_for_tag(Some(&mkv)), None);
    }

    // ── AV1 av1C extension-atom path (round 10) ──────────────────────────────

    /// Build one OBU header byte with `(obu_type, ext_flag, has_size_field)`
    /// per AV1 spec §5.3.2. obu_forbidden_bit and obu_reserved_1bit are 0.
    fn av1_obu_header(obu_type: u8, ext_flag: bool, has_size_field: bool) -> u8 {
        let mut b = (obu_type & 0x0F) << 3;
        if ext_flag {
            b |= 0x04;
        }
        if has_size_field {
            b |= 0x02;
        }
        b
    }

    /// Encode a uleb128 value to bytes (canonical, terminating byte has
    /// MSB clear). Used to build synthetic OBU streams for the tests.
    fn av1_uleb128(mut value: u32) -> Vec<u8> {
        if value == 0 {
            return vec![0];
        }
        let mut out = Vec::new();
        while value > 0 {
            let mut b = (value & 0x7F) as u8;
            value >>= 7;
            if value > 0 {
                b |= 0x80;
            }
            out.push(b);
        }
        out
    }

    /// Build a synthetic AV1 temporal unit of `[Temporal Delimiter] +
    /// [Sequence Header obu_type=1 with given payload] + [Frame Header
    /// obu_type=3 with empty payload]`. Used to exercise the OBU walker.
    fn av1_synth_temporal_unit(seq_header_payload: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        // OBU_TEMPORAL_DELIMITER (type 2), has_size_field=1, payload empty.
        out.push(av1_obu_header(2, false, true));
        out.extend_from_slice(&av1_uleb128(0));
        // OBU_SEQUENCE_HEADER (type 1), has_size_field=1, payload as given.
        out.push(av1_obu_header(1, false, true));
        out.extend_from_slice(&av1_uleb128(seq_header_payload.len() as u32));
        out.extend_from_slice(seq_header_payload);
        // OBU_FRAME_HEADER (type 3), has_size_field=1, payload empty.
        out.push(av1_obu_header(3, false, true));
        out.extend_from_slice(&av1_uleb128(0));
        out
    }

    /// `extract_av1_sequence_header_obu` returns the full Sequence Header
    /// OBU (header byte + uleb128 size + payload) — bytes exactly as they
    /// appear in the input temporal unit.
    #[test]
    fn av1_extract_sequence_header_obu_returns_full_obu_bytes() {
        let sh_payload = [0xAA, 0xBB, 0xCC];
        let tu = av1_synth_temporal_unit(&sh_payload);
        let sh = extract_av1_sequence_header_obu(&tu).expect("seq header present");
        // OBU header byte = type=1, has_size=1 → 0x0A.
        assert_eq!(sh[0], 0x0A);
        // Then uleb128(3) = single byte 0x03.
        assert_eq!(sh[1], 0x03);
        // Then payload verbatim.
        assert_eq!(&sh[2..], &sh_payload);
        // Total = 1 (header) + 1 (uleb) + 3 (payload) = 5 bytes.
        assert_eq!(sh.len(), 5);
    }

    /// When the temporal unit carries no Sequence Header OBU,
    /// `extract_av1_sequence_header_obu` returns `None` and the decoder
    /// falls back to the round-8 (codec_type, width, height) path.
    #[test]
    fn av1_extract_sequence_header_obu_none_when_absent() {
        let mut tu = Vec::new();
        // Only a Temporal Delimiter and a Frame Header — no Sequence Header.
        tu.push(av1_obu_header(2, false, true));
        tu.extend_from_slice(&av1_uleb128(0));
        tu.push(av1_obu_header(3, false, true));
        tu.extend_from_slice(&av1_uleb128(0));
        assert!(extract_av1_sequence_header_obu(&tu).is_none());
    }

    /// An obu_forbidden_bit set to 1 means the buffer is not a valid OBU
    /// stream — the extractor must refuse rather than mis-walk it.
    #[test]
    fn av1_extract_sequence_header_obu_rejects_forbidden_bit() {
        // Header with obu_forbidden_bit (MSB) set.
        let buf = [0x80u8, 0x00];
        assert!(extract_av1_sequence_header_obu(&buf).is_none());
    }

    /// `obu_has_size_field = 0` means the low-overhead bitstream format
    /// isn't in use; the walker can't safely advance and returns `None`.
    #[test]
    fn av1_extract_sequence_header_obu_requires_size_field() {
        // OBU_SEQUENCE_HEADER (type 1) with has_size_field=0.
        let buf = [av1_obu_header(1, false, false), 0xAA];
        assert!(extract_av1_sequence_header_obu(&buf).is_none());
    }

    /// A Sequence Header OBU whose payload's uleb128 size points past the
    /// buffer end must be rejected (no out-of-bounds read).
    #[test]
    fn av1_extract_sequence_header_obu_rejects_truncated_payload() {
        let mut buf = Vec::new();
        buf.push(av1_obu_header(1, false, true));
        buf.extend_from_slice(&av1_uleb128(99)); // claims 99 bytes...
        buf.extend_from_slice(&[0xAA, 0xBB]); // ...but only 2 follow.
        assert!(extract_av1_sequence_header_obu(&buf).is_none());
    }

    /// `build_av1c_config_record` lays out the av1C body per AV1 ISOBMFF
    /// binding spec §2.3.3: first byte `marker=1, version=1` (= `0x81`),
    /// then 3 bytes of packed bit-fields, then `configOBUs` containing
    /// the Sequence Header OBU verbatim.
    #[test]
    fn av1c_marker_and_version_byte_is_0x81() {
        let sh = [0x0A, 0x01, 0x00]; // minimal SH OBU (header + uleb128(1) + 1 byte payload).
        let av1c = build_av1c_config_record(&sh);
        assert_eq!(
            av1c[0], 0x81,
            "marker=1 in bit 7, version=1 in bits 6..0 = 0x81"
        );
    }

    /// av1C header byte 3 must be `0` — reserved(3) + iPDP(1)=0 +
    /// reserved(4). We never signal initial_presentation_delay here.
    #[test]
    fn av1c_byte_3_is_zero_reserved() {
        let sh = [0x0A, 0x01, 0x00];
        let av1c = build_av1c_config_record(&sh);
        assert!(av1c.len() >= 4);
        assert_eq!(av1c[3], 0);
    }

    /// av1C `configOBUs` field (bytes 4..) must equal the Sequence Header
    /// OBU bytes passed in, verbatim. The binding spec §2.3.4 mandates the
    /// Sequence Header be the first OBU in `configOBUs` when present.
    #[test]
    fn av1c_configobus_includes_sequence_header_obu_verbatim() {
        let sh: Vec<u8> = (0..7).collect();
        let av1c = build_av1c_config_record(&sh);
        assert_eq!(&av1c[4..], &sh);
    }

    /// Header bit-fields for `seq_profile = 1, seq_level_idx = 5` (a
    /// reduced-still-picture-header SH) must land in the right bit
    /// positions of byte 1. byte1 = (1<<5) | 5 = 0x25.
    #[test]
    fn av1c_byte_1_packs_seq_profile_and_level() {
        // Build a synthetic SH payload: seq_profile=1 (3 bits), still=0,
        // reduced_still=1, seq_level_idx[0]=5 (5 bits). MSB-packed:
        // 001 0 1 00101 = 00101 00101 padded with zeros.
        // Bits: 0_0_1 (profile=1) | 0 (still) | 1 (reduced) | 00101 (level)
        // = 0010_1001_01 + padding → 0x29, 0x40.
        let sh_payload = [0b0010_1001u8, 0b0100_0000u8];
        let mut tu = Vec::new();
        tu.push(av1_obu_header(1, false, true));
        tu.extend_from_slice(&av1_uleb128(sh_payload.len() as u32));
        tu.extend_from_slice(&sh_payload);

        let sh_obu = extract_av1_sequence_header_obu(&tu).expect("seq header present");
        let av1c = build_av1c_config_record(sh_obu);
        // byte 1: profile in bits 7..5, level in bits 4..0.
        assert_eq!(av1c[1] >> 5, 1, "seq_profile = 1");
        assert_eq!(av1c[1] & 0x1F, 5, "seq_level_idx_0 = 5");
    }

    /// `parse_av1_seq_header_fields` on a reduced-still-picture-header
    /// payload must recover `seq_profile` and `seq_level_idx_0`, with
    /// `seq_tier_0 = 0` per the spec.
    #[test]
    fn av1_seq_header_fields_reduced_still_picture_header() {
        // profile=2, still=1, reduced=1, level=12.
        // 010 1 1 01100 = 0101_1011_00 + padding → 0x5B, 0x00.
        let payload = [0b0101_1011u8, 0b0000_0000u8];
        let f = parse_av1_seq_header_fields(&payload);
        assert_eq!(f.seq_profile, 2);
        assert_eq!(f.seq_level_idx_0, 12);
        assert_eq!(f.seq_tier_0, 0);
    }

    /// Defaults must be 8-bit 4:2:0 main-profile when the payload is empty
    /// or unparseable — `configOBUs` then carries the SH OBU verbatim.
    #[test]
    fn av1_seq_header_fields_defaults_on_empty() {
        let f = parse_av1_seq_header_fields(&[]);
        let d = Av1SeqHeaderFields::defaults();
        assert_eq!(f, d);
        assert_eq!(d.high_bitdepth, 0);
        assert_eq!(d.chroma_subsampling_x, 1);
        assert_eq!(d.chroma_subsampling_y, 1);
    }

    // ── VVC (H.266) helpers ──────────────────────────────────────────────────
    //
    // Build a 2-byte VVC NAL unit header with the given nal_unit_type. The
    // top two bits (forbidden_zero_bit + nuh_reserved_zero_bit) are 0;
    // nuh_layer_id is 0; nuh_temporal_id_plus1 is 1. This is the minimum
    // valid header shape per H.266 §7.3.1.2 / §7.4.2.2.
    fn vvc_hdr(nut: u8) -> [u8; 2] {
        [0x00, ((nut & 0x1F) << 3) | 0x01]
    }

    // Build a single Annex-B byte-stream NAL unit: 3-byte start code prefix
    // + 2-byte header + an opaque RBSP byte. The 4-byte form is exercised
    // in a dedicated test.
    fn vvc_annex_b_nal(nut: u8, rbsp_byte: u8) -> Vec<u8> {
        let hdr = vvc_hdr(nut);
        vec![0x00, 0x00, 0x01, hdr[0], hdr[1], rbsp_byte]
    }

    #[test]
    fn vvc_nal_unit_type_extracts_5_bit_field() {
        for &nut in &[
            VVC_NUT_TRAIL,
            VVC_NUT_IDR_W_RADL,
            VVC_NUT_VPS,
            VVC_NUT_SPS,
            VVC_NUT_PPS,
            VVC_NUT_PH,
            VVC_NUT_AUD,
        ] {
            let h = vvc_hdr(nut);
            assert_eq!(vvc_nal_unit_type(&h), Some(nut), "round-trip nut {nut}");
        }
    }

    #[test]
    fn vvc_nal_unit_type_rejects_nonzero_top_bits() {
        // forbidden_zero_bit set.
        assert_eq!(vvc_nal_unit_type(&[0x80, 0x08]), None);
        // nuh_reserved_zero_bit set.
        assert_eq!(vvc_nal_unit_type(&[0x40, 0x08]), None);
    }

    #[test]
    fn vvc_nal_unit_type_short_input_is_none() {
        assert_eq!(vvc_nal_unit_type(&[]), None);
        assert_eq!(vvc_nal_unit_type(&[0x00]), None);
    }

    #[test]
    fn vvc_vcl_classification_matches_table_5() {
        // VCL types: 0..=11 per H.266 Table 5.
        for nut in 0..=11u8 {
            assert!(vvc_is_vcl_nut(nut), "{nut} should be VCL");
        }
        // Non-VCL: parameter sets, PH, AUD, SEI, etc.
        for &nut in &[
            VVC_NUT_OPI,
            VVC_NUT_DCI,
            VVC_NUT_VPS,
            VVC_NUT_SPS,
            VVC_NUT_PPS,
            VVC_NUT_PREFIX_APS,
            VVC_NUT_PH,
            VVC_NUT_AUD,
        ] {
            assert!(!vvc_is_vcl_nut(nut), "{nut} should not be VCL");
        }
    }

    #[test]
    fn vvc_split_nal_units_three_byte_start_codes() {
        // SPS + PPS + IDR — three NALs with 3-byte start codes back-to-back.
        let mut buf = Vec::new();
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_SPS, 0xAA));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_PPS, 0xBB));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_IDR_W_RADL, 0xCC));

        let nals = split_vvc_nal_units(&buf);
        assert_eq!(nals.len(), 3);
        // Each NAL is exactly the 2-byte header + 1 RBSP byte = 3 bytes.
        for (_, len) in &nals {
            assert_eq!(*len, 3);
        }
        // First NAL is SPS.
        let (off0, len0) = nals[0];
        assert_eq!(
            vvc_nal_unit_type(&buf[off0..off0 + len0]),
            Some(VVC_NUT_SPS)
        );
    }

    #[test]
    fn vvc_split_nal_units_four_byte_start_codes() {
        // VPS + SPS with 4-byte start codes (00 00 00 01 … 00 00 00 01 …).
        let mut buf = Vec::new();
        buf.extend_from_slice(&[0x00, 0x00, 0x00, 0x01]);
        buf.extend_from_slice(&vvc_hdr(VVC_NUT_VPS));
        buf.push(0x11);
        buf.extend_from_slice(&[0x00, 0x00, 0x00, 0x01]);
        buf.extend_from_slice(&vvc_hdr(VVC_NUT_SPS));
        buf.push(0x22);
        let nals = split_vvc_nal_units(&buf);
        assert_eq!(nals.len(), 2, "two NALs expected: {nals:?}");
        let (off0, len0) = nals[0];
        let (off1, len1) = nals[1];
        assert_eq!(
            vvc_nal_unit_type(&buf[off0..off0 + len0]),
            Some(VVC_NUT_VPS)
        );
        assert_eq!(
            vvc_nal_unit_type(&buf[off1..off1 + len1]),
            Some(VVC_NUT_SPS)
        );
    }

    #[test]
    fn vvc_extract_nals_of_type_returns_only_matching() {
        let mut buf = Vec::new();
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_VPS, 0xA0));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_SPS, 0xA1));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_SPS, 0xA2));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_PPS, 0xA3));
        let sps = extract_vvc_nals_of_type(&buf, VVC_NUT_SPS);
        assert_eq!(sps.len(), 2);
        assert_eq!(sps[0][2], 0xA1);
        assert_eq!(sps[1][2], 0xA2);
        let pps = extract_vvc_nals_of_type(&buf, VVC_NUT_PPS);
        assert_eq!(pps.len(), 1);
        let none = extract_vvc_nals_of_type(&buf, VVC_NUT_AUD);
        assert!(none.is_empty());
    }

    #[test]
    fn vvc_extract_config_prefix_stops_at_first_vcl() {
        // VPS + SPS + PPS + IDR → prefix is VPS+SPS+PPS bytes.
        let mut buf = Vec::new();
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_VPS, 0x11));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_SPS, 0x22));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_PPS, 0x33));
        let vcl_off = buf.len();
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_IDR_W_RADL, 0x44));
        let prefix = extract_vvc_config_prefix(&buf).expect("prefix present");
        assert_eq!(prefix.len(), vcl_off);
        // Sanity: it round-trips through the NAL walker as 3 NALs.
        assert_eq!(split_vvc_nal_units(prefix).len(), 3);
    }

    #[test]
    fn vvc_extract_config_prefix_none_when_starts_with_vcl() {
        let buf = vvc_annex_b_nal(VVC_NUT_IDR_W_RADL, 0x77);
        assert!(extract_vvc_config_prefix(&buf).is_none());
    }

    #[test]
    fn vvc_extract_config_prefix_none_on_empty_or_no_start_codes() {
        assert!(extract_vvc_config_prefix(&[]).is_none());
        assert!(extract_vvc_config_prefix(&[1, 2, 3, 4]).is_none());
    }

    #[test]
    fn vvc_decoder_config_record_byte_0_is_0xfe() {
        // Reserved(5)=0b11111 | LengthSizeMinusOne(2)=3 | ptl_present(1)=0
        // → 0b11111110 = 0xFE.
        let mut prefix = Vec::new();
        prefix.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_SPS, 0xAA));
        let r = build_vvc_decoder_config_record(&prefix);
        assert_eq!(r[0], 0xFE);
    }

    #[test]
    fn vvc_decoder_config_record_lists_only_present_arrays() {
        // VPS + SPS + PPS prefix → num_of_arrays = 3.
        let mut prefix = Vec::new();
        prefix.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_VPS, 0x10));
        prefix.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_SPS, 0x20));
        prefix.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_PPS, 0x30));
        let r = build_vvc_decoder_config_record(&prefix);
        assert_eq!(r[0], 0xFE);
        assert_eq!(r[1], 3, "expected num_of_arrays=3 for VPS+SPS+PPS");
    }

    #[test]
    fn vvc_decoder_config_record_array_layout() {
        // VPS prefix only — verify the first array header byte equals
        // NAL_unit_type (array_completeness=0, reserved=0).
        let mut prefix = Vec::new();
        prefix.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_VPS, 0xCC));
        let r = build_vvc_decoder_config_record(&prefix);
        // Header byte 0 = 0xFE, byte 1 = num_of_arrays = 1.
        assert_eq!(r[0], 0xFE);
        assert_eq!(r[1], 1);
        // Array entry: byte 2 = NAL_unit_type (with top 3 bits zero).
        assert_eq!(r[2] & 0x1F, VVC_NUT_VPS);
        // Bytes 3..5 = num_nalus = 1 (BE u16).
        assert_eq!(&r[3..5], &[0x00, 0x01]);
        // Bytes 5..7 = nal_unit_length = 3 (header + 1 RBSP byte).
        assert_eq!(&r[5..7], &[0x00, 0x03]);
        // Bytes 7..10 = NAL bytes (header + 0xCC).
        let hdr = vvc_hdr(VVC_NUT_VPS);
        assert_eq!(r[7], hdr[0]);
        assert_eq!(r[8], hdr[1]);
        assert_eq!(r[9], 0xCC);
    }

    #[test]
    fn vvc_decoder_config_record_dci_array_omits_num_nalus() {
        // Per §11.2.4.2.2: DCI_NUT and OPI_NUT arrays omit the `num_nalus`
        // u16 field. Verify the DCI array body is shorter than a VPS one.
        let mut prefix_dci = Vec::new();
        prefix_dci.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_DCI, 0xDD));
        let r_dci = build_vvc_decoder_config_record(&prefix_dci);

        let mut prefix_vps = Vec::new();
        prefix_vps.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_VPS, 0xEE));
        let r_vps = build_vvc_decoder_config_record(&prefix_vps);

        // VPS adds 2 bytes (num_nalus u16) over DCI.
        assert_eq!(r_vps.len(), r_dci.len() + 2);
    }

    #[test]
    fn vvc_split_access_units_single_picture_with_param_sets() {
        // Single AU: VPS + SPS + PPS + IDR slice. The parameter sets ride
        // along with the first (and only) access unit.
        let mut buf = Vec::new();
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_VPS, 0x01));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_SPS, 0x02));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_PPS, 0x03));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_IDR_W_RADL, 0x04));
        let units = split_vvc_access_units(&buf);
        assert_eq!(units.len(), 1);
        assert_eq!(units[0], &buf[..]);
    }

    #[test]
    fn vvc_split_access_units_two_pictures_first_keeps_param_sets() {
        // AU 0: VPS + SPS + PPS + IDR. AU 1: TRAIL slice (next picture).
        // Without AUD/PH the splitter must open AU 1 at the next VCL when
        // a VCL has already been emitted in the current pending unit.
        let mut au0 = Vec::new();
        au0.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_VPS, 0x01));
        au0.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_SPS, 0x02));
        au0.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_PPS, 0x03));
        au0.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_IDR_W_RADL, 0x04));
        let mut au1 = Vec::new();
        au1.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_TRAIL, 0x05));

        let mut buf = Vec::new();
        buf.extend_from_slice(&au0);
        buf.extend_from_slice(&au1);
        let units = split_vvc_access_units(&buf);
        assert_eq!(units.len(), 2);
        assert_eq!(units[0], &au0[..]);
        assert_eq!(units[1], &au1[..]);
    }

    #[test]
    fn vvc_split_access_units_aud_starts_new_unit() {
        // AU 0: SPS + IDR. AU 1: AUD + TRAIL — the AUD opens AU 1 even
        // though the existing splitter logic would also fire on the VCL
        // transition. Either rule fires at the AUD boundary.
        let mut buf = Vec::new();
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_SPS, 0x01));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_IDR_W_RADL, 0x02));
        let au1_start = buf.len();
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_AUD, 0x03));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_TRAIL, 0x04));
        let units = split_vvc_access_units(&buf);
        assert_eq!(units.len(), 2);
        assert_eq!(units[1].as_ptr(), buf[au1_start..].as_ptr());
    }

    #[test]
    fn vvc_split_access_units_ph_starts_new_unit() {
        // Per H.266 §7.4.2.4, the picture header (PH_NUT) begins a new
        // picture; the splitter opens AU 1 at PH even without an AUD.
        let mut buf = Vec::new();
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_SPS, 0x01));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_PH, 0x02));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_IDR_W_RADL, 0x03));
        let au1_start = buf.len();
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_PH, 0x04));
        buf.extend_from_slice(&vvc_annex_b_nal(VVC_NUT_TRAIL, 0x05));
        let units = split_vvc_access_units(&buf);
        assert_eq!(units.len(), 2);
        assert_eq!(units[1].as_ptr(), buf[au1_start..].as_ptr());
    }

    #[test]
    fn vvc_split_access_units_empty_buffer_yields_nothing() {
        assert!(split_vvc_access_units(&[]).is_empty());
    }

    #[test]
    fn vvc_codec_type_is_vvc1_fourcc() {
        let expected = u32::from_be_bytes(*b"vvc1");
        assert_eq!(super::K_CM_VIDEO_CODEC_TYPE_VVC, expected);
        assert_eq!(super::K_CM_VIDEO_CODEC_TYPE_VVC, 0x7676_6331);
    }

    // ── VP9 configuration record ─────────────────────────────────────────

    fn vp9_fields() -> super::Vp9ConfigFields {
        super::Vp9ConfigFields {
            profile: 0,
            bit_depth: 8,
            color_space: 0,
            full_range: false,
            subsampling_x: true,
            subsampling_y: true,
            width: 64,
            height: 64,
        }
    }

    /// Records equal, byte for byte, the `vpcC` box bodies a black-box
    /// muxer wrote for streams with the same header facts (8-bit 4:2:0;
    /// profile-1 4:4:4; profile-2 10-bit; BT.709 full range; profile-3
    /// 12-bit 4:2:2 BT.601; profile-3 10-bit sRGB).
    #[test]
    fn vp9_config_record_matches_observed_boxes() {
        use super::build_vp9_config_record as build;
        let base = vp9_fields();
        assert_eq!(
            build(&base).unwrap(),
            [1, 0, 0, 0, 0x00, 0x0a, 0x82, 2, 2, 2, 0, 0]
        );
        let p1 = super::Vp9ConfigFields {
            profile: 1,
            subsampling_x: false,
            subsampling_y: false,
            ..base
        };
        assert_eq!(
            build(&p1).unwrap(),
            [1, 0, 0, 0, 0x01, 0x0a, 0x86, 2, 2, 2, 0, 0]
        );
        let p2 = super::Vp9ConfigFields {
            profile: 2,
            bit_depth: 10,
            ..base
        };
        assert_eq!(
            build(&p2).unwrap(),
            [1, 0, 0, 0, 0x02, 0x0a, 0xa2, 2, 2, 2, 0, 0]
        );
        let bt709_full = super::Vp9ConfigFields {
            color_space: 2,
            full_range: true,
            ..base
        };
        assert_eq!(
            build(&bt709_full).unwrap(),
            [1, 0, 0, 0, 0x00, 0x0a, 0x83, 2, 2, 1, 0, 0]
        );
        let p3_422 = super::Vp9ConfigFields {
            profile: 3,
            bit_depth: 12,
            color_space: 1,
            subsampling_y: false,
            ..base
        };
        assert_eq!(
            build(&p3_422).unwrap(),
            [1, 0, 0, 0, 0x03, 0x0a, 0xc4, 2, 2, 5, 0, 0]
        );
        let rgb = super::Vp9ConfigFields {
            profile: 3,
            bit_depth: 10,
            color_space: 7,
            full_range: true,
            subsampling_x: false,
            subsampling_y: false,
            ..base
        };
        assert_eq!(
            build(&rgb).unwrap(),
            [1, 0, 0, 0, 0x03, 0x0a, 0xa7, 2, 2, 0, 0, 0]
        );
    }

    /// Matrix codes for the remaining colour spaces, and no record for
    /// 4:4:0 (no `chromaSubsampling` code).
    #[test]
    fn vp9_config_record_matrix_codes_and_440() {
        use super::build_vp9_config_record as build;
        for (color_space, matrix) in [(0, 2), (1, 5), (2, 1), (3, 6), (4, 7), (5, 9), (6, 2)] {
            let f = super::Vp9ConfigFields {
                color_space,
                ..vp9_fields()
            };
            assert_eq!(build(&f).unwrap()[9], matrix, "color_space {color_space}");
        }
        let f440 = super::Vp9ConfigFields {
            subsampling_x: false,
            subsampling_y: true,
            ..vp9_fields()
        };
        assert!(build(&f440).is_none());
    }

    /// Level from the picture limits of the VP9 levels table.
    #[test]
    fn vp9_level_from_picture_limits() {
        use super::vp9_level_for_picture as level;
        assert_eq!(level(64, 64), 10);
        assert_eq!(level(256, 144), 10);
        assert_eq!(level(384, 192), 11);
        assert_eq!(level(640, 384), 21);
        assert_eq!(level(1280, 720), 31);
        assert_eq!(level(1920, 1080), 40);
        assert_eq!(level(3840, 2160), 50);
        assert_eq!(level(7680, 4320), 60);
        // Narrow pictures are bounded by the side limit, not the area.
        assert_eq!(level(600, 16), 11);
        assert_eq!(level(40_000, 16), 62);
    }

    /// The record is sniffed from a key frame and from nothing else.
    #[test]
    fn vp9_config_record_only_from_key_frames() {
        let ivf = std::fs::read(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/tests/fixtures/vp9_64x64_2f.ivf"
        ))
        .unwrap();
        // IVF: 32-byte file header, then 12-byte frame headers.
        let first_len = u32::from_le_bytes(ivf[32..36].try_into().unwrap()) as usize;
        let key = &ivf[44..44 + first_len];
        let inter = &ivf[44 + first_len + 12..];
        assert_eq!(
            super::vp9_config_record_for(key).unwrap(),
            [1, 0, 0, 0, 0x00, 0x0a, 0x82, 2, 2, 2, 0, 0]
        );
        assert!(super::vp9_config_record_for(inter).is_none());
        assert!(super::vp9_config_record_for(&[]).is_none());
    }
}
