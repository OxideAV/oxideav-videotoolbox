//! VTDecompressionSession-backed H.264, HEVC and VVC decoders.
//!
//! # Design
//!
//! The decoders share one NAL-stream core ([`NalVtDecoder`]):
//!
//! * **Parameter sets** come from the container's configuration record
//!   in `CodecParameters::extradata` (`avcC` per ISO/IEC 14496-15 §5.3.3,
//!   `hvcC` per §8.3.3, `vvcC` per §11.2.4, or Annex-B-framed parameter
//!   sets) *and* from the stream itself. They are kept by id in a
//!   bounded store (`oxideav_bitstream::nal::ParameterSetStore`: one
//!   slot per id the standards allow, a size limit per unit), so a
//!   stream cannot make the decoder grow. The `CMVideoFormatDescription`
//!   is built from them with
//!   `CMVideoFormatDescriptionCreateFromH264ParameterSets` /
//!   `…HEVCParameterSets`, or around a `vvcC` atom for VVC. When the
//!   sets change mid-stream the live session is asked whether it takes
//!   the new description, and is re-created when it does not.
//! * **Framing** is detected per packet: a packet that starts with an
//!   Annex-B start code is split on start codes; any other packet is
//!   length-prefixed with the configuration record's
//!   `lengthSizeMinusOne + 1` (4 when no record was seen). A packet that
//!   carries several coded pictures is cut where the stream parser
//!   reports the first slice of the next picture (H.264 §7.4.1.2.4,
//!   H.265 §7.4.2.4.5, H.266 §7.4.2.4.4), and for a slice it cannot
//!   read — no parameter sets for it — where the slice's own first
//!   syntax element says a picture starts. A length-prefixed sample cut
//!   short keeps the NAL units that arrived whole. Each access unit is re-framed
//!   with 4-byte lengths and handed to VideoToolbox as one
//!   `CMSampleBuffer`. The two access units of an H.264 frame coded as a
//!   field pair share one: a sample buffer holds frames, and one image
//!   buffer is due per frame. The first field waits for the picture
//!   after it, or for `flush`.
//! * **Output order.** VideoToolbox returns pictures in decode order
//!   (measured: `kVTDecodeFrame_EnableTemporalProcessing` defers the
//!   callbacks but never re-orders them). Each access unit is submitted
//!   with a sequence stamp, its picture order count comes from the
//!   stream parser (`crate::nalfront`), and decoded pictures wait in a
//!   buffer sorted by order count until the stream's reorder depth is
//!   exceeded, the container's decode timeline (`dts`) proves they are
//!   due, a new coded video sequence starts, or `flush` — the
//!   `VTDecompressionSessionWaitForAsynchronousFrames` barrier — drains
//!   everything.
//! * **Syntax.** Every bit of stream syntax these decoders need is read
//!   by `oxideav-bitstream`; they hold no parser of their own. HEVC
//!   sequences whose parameter sets carry a multilayer, 3D or screen
//!   content coding extension are read as far as display order and the
//!   stream description need (the general syntax and the head of each
//!   slice header); whether the pictures decode is VideoToolbox's call.
//! * **Labels.** The output label is negotiated once (see
//!   [`crate::pixbuf`]): the container's declared pixel format when
//!   VideoToolbox can emit it, otherwise the layout the SPS describes
//!   (chroma format × bit depth). VideoToolbox is asked for exactly that
//!   layout and the frames are converted into it, so
//!   [`Decoder::output_pixel_format`] and the planes always agree. A
//!   new SPS describing a different layout (an 8-bit → 10-bit switch)
//!   re-negotiates the label when the session is re-created.
//! * **Output description.** [`Decoder::output_params`] answers the
//!   picture size after cropping (ITU-T H.264 §7.4.2.1.1 frame cropping,
//!   H.265 §7.4.3.2.1 / H.266 §7.4.3.4 conformance window), the label
//!   and the colour signal of the VUI from the first parameter sets,
//!   before the first frame. Each decoded picture carries the geometry
//!   VideoToolbox delivered it in, and the first picture of a different
//!   shape is preceded by one [`Frame::StreamParams`] event and one
//!   [`Decoder::output_params_generation`] bump — after every queued
//!   picture of the old shape, also across `flush` drains and `reset`.
//! * **Errors.** A parameter set the stream syntax rules out is
//!   `InvalidData` before the OS is called; what the OS declines is
//!   `Unsupported`; allocation failures are `ResourceExhausted`.
//!
//! # Options
//!
//! * `options["hardware"]` — `require` / `enable` / `disable`: the
//!   video-decoder specification of the session.
//! * `options["interlaced"]` — `any` (default) or `hardware`. H.264
//!   streams that allow field coding (`frame_mbs_only_flag` 0) are
//!   decoded by VideoToolbox's own software on hosts whose video chip
//!   refuses them, and those pictures are not bit-exact (see the
//!   README). With `hardware` such a stream gets a session that
//!   requires the chip, and construction reports `Unsupported` when
//!   there is none, so a caller can pick another decoder.

use std::collections::{HashMap, VecDeque};
use std::ffi::c_void;
use std::sync::{Arc, Mutex};

use oxideav_bitstream::nal::{ParameterSetKind, ParameterSetStore};
use oxideav_bitstream::{BitstreamError, h264};
use oxideav_core::{
    CodecId, CodecParameters, ColorRange, ColorSignal, Decoder, Error, Frame, Packet, PixelFormat,
    Result,
};

use crate::blob;
use crate::encoder::{
    HardwareMode, build_hw_spec_dict, cm_format_error, parse_hardware_mode, vt_decode_error,
    vt_error, vt_session_error,
};
use crate::nalfront::{CodedField, Front, Units, build_vvcc, sps_facts};
use crate::pixbuf;
use crate::shape::{Shape, ShapeTracker};
use crate::surface::{self, Arrived, CV_PIXEL_BUFFER_SURFACE, Picture};
use crate::sys::{self, CMSampleTimingInfo, CMTime, K_OS_STATUS_NO_ERROR};

pub use crate::nalfront::NalCodec;

#[doc(hidden)]
pub use crate::nalfront::{
    ParamSets, annex_b_nals, packet_nals, split_access_units, starts_with_start_code,
};

// ─────────────────────────── Callback state ───────────────────────────────────

/// A decoded picture as the output callback files it: the picture (a
/// copy, or the buffer itself for a consumer that asked for surfaces),
/// the label VideoToolbox delivered it in, the buffer's
/// `(width, height)` and the sequence stamp it was submitted with.
type Delivered = (Arrived, PixelFormat, (u32, u32), Option<i64>);

struct CallbackState {
    /// Decoded pictures with the label VideoToolbox delivered them in,
    /// the buffer's `(width, height)` and the sequence stamp they were
    /// submitted with.
    frames: VecDeque<Delivered>,
    /// Typed at the point of failure, so the status's meaning is not
    /// lost on the way out of the callback.
    error: Option<Error>,
    /// Status saying the session is gone (see `sys::is_session_lost`).
    lost: Option<i32>,
    /// Keep each picture's buffer instead of copying it out (the
    /// consumer asked for `CV_PIXEL_BUFFER_SURFACE` frames).
    surfaces: bool,
}

impl CallbackState {
    fn new(surfaces: bool) -> Arc<Mutex<Self>> {
        Arc::new(Mutex::new(Self {
            frames: VecDeque::new(),
            error: None,
            lost: None,
            surfaces,
        }))
    }
}

/// Timescale of the sequence stamp each access unit is submitted with
/// (the value is the submission index; the picture comes back carrying
/// it, which is how the decoded picture is matched to its metadata).
const SEQ_TIMESCALE: i32 = 1;

unsafe extern "C" fn decomp_callback(
    output_callback_ref_con: *mut c_void,
    _source_frame_ref_con: *mut c_void,
    status: i32,
    _info_flags: u32,
    image_buffer: sys::CVImageBufferRef,
    presentation_time_stamp: CMTime,
    _presentation_duration: CMTime,
) {
    let state_ptr = output_callback_ref_con as *const Mutex<CallbackState>;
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
        guard.error = Some(vt_decode_error("VT decode callback", status));
        return;
    }
    if image_buffer.is_null() {
        return;
    }

    let vt = match sys::vtable() {
        Ok(v) => v,
        Err(e) => {
            guard.error = Some(Error::unsupported(format!("vtable in callback: {e}")));
            return;
        }
    };

    match unsafe { surface::take(vt, image_buffer, guard.surfaces) } {
        Ok((f, label, dims)) => {
            // The CMTime handed back is the sequence stamp the sample was
            // submitted with.
            let seq = (presentation_time_stamp.is_valid()
                && presentation_time_stamp.timescale == SEQ_TIMESCALE)
                .then_some(presentation_time_stamp.value);
            guard.frames.push_back((f, label, dims, seq));
        }
        Err(e) => guard.error = Some(e),
    }
}

// ─────────────────────────── Session creation ─────────────────────────────────

/// Create the decompression session for `fmt_desc`, asking for the
/// negotiated output pixel format (`request`).
///
/// `hw_mode` (from `options["hardware"]`) selects the optional
/// video-decoder-specification dictionary
/// (`kVTVideoDecoderSpecification_{Require,Enable}HardwareAcceleratedVideoDecoder`
/// per `VTDecompressionProperties.h`); `None` keeps VT's default policy.
fn create_vt_session(
    vt: &sys::Vtable,
    fmt_desc: sys::CMVideoFormatDescriptionRef,
    request: u32,
    state: &Arc<Mutex<CallbackState>>,
    hw_mode: Option<HardwareMode>,
    surfaces: bool,
) -> Result<sys::VTDecompressionSessionRef> {
    let pixel_fmt_num = unsafe { sys::cf_number_i32(vt, request as i32) };
    // Keyed by the framework's own `kCVPixelBufferPixelFormatTypeKey`
    // constant (a CFString built from the symbol's *name* never matches
    // and the request is silently ignored). Buffers that are handed out
    // are also asked to be bindable by a renderer.
    let dest_attrs = unsafe {
        sys::decode_destination_attributes(vt, pixel_fmt_num as sys::CFTypeRef, surfaces)
    };

    let state_raw = Arc::as_ptr(state) as *mut c_void;
    let record = sys::VTDecompressionOutputCallbackRecord {
        decomp_output_callback: decomp_callback,
        decomp_output_ref_con: state_raw,
    };

    let hw_spec = match hw_mode {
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

    if !hw_spec.is_null() {
        unsafe { (vt.cf_release)(hw_spec) };
    }
    unsafe { (vt.cf_release)(dest_attrs) };
    unsafe { (vt.cf_release)(pixel_fmt_num) };

    if status != K_OS_STATUS_NO_ERROR {
        Err(vt_session_error("VTDecompressionSessionCreate", status))
    } else {
        Ok(session)
    }
}

/// Submit one access unit (NAL units re-framed with 4-byte lengths) to a
/// VT session. `fmt_desc` must be the format description the session was
/// created with, or one it accepted since. `stamp` is the CMTime the
/// frame comes back with. Returns the decode call's own status.
fn submit_access_unit(
    vt: &sys::Vtable,
    session: sys::VTDecompressionSessionRef,
    fmt_desc: sys::CMVideoFormatDescriptionRef,
    nal_units: &[&[u8]],
    stamp: CMTime,
) -> Result<sys::OSStatus> {
    // The length-prefixed payload (4-byte big-endian length per NAL,
    // matching the `NALUnitHeaderLength` of 4 the format description was
    // created with), written straight into the malloc'd block CoreMedia
    // takes over: the default block allocator frees it.
    let avcc_len: usize = nal_units.iter().map(|nal| 4 + nal.len()).sum();
    // SAFETY: `ptr` holds `avcc_len` bytes, exactly the sum of the pieces
    // copied, which cannot overlap a fresh allocation.
    let data_copy = unsafe {
        let ptr = libc_malloc(avcc_len);
        if ptr.is_null() {
            return Err(Error::resource_exhausted(
                "malloc for CMBlockBuffer data failed",
            ));
        }
        let mut at = ptr as *mut u8;
        for nal in nal_units {
            let len = (nal.len() as u32).to_be_bytes();
            std::ptr::copy_nonoverlapping(len.as_ptr(), at, 4);
            std::ptr::copy_nonoverlapping(nal.as_ptr(), at.add(4), nal.len());
            at = at.add(4 + nal.len());
        }
        ptr
    };

    let mut block_buf: sys::CMBlockBufferRef = std::ptr::null_mut();
    let status = unsafe {
        (vt.cm_block_create_with_mem)(
            std::ptr::null_mut(), // structure allocator = kCFAllocatorDefault
            data_copy,
            avcc_len,
            std::ptr::null_mut(), // block allocator = kCFAllocatorDefault = will free data_copy
            std::ptr::null(),     // custom block source
            0,                    // offset
            avcc_len,
            0, // flags
            &mut block_buf,
        )
    };

    if status != K_OS_STATUS_NO_ERROR {
        // Free our copy since CF won't.
        unsafe { libc_free(data_copy) };
        return Err(vt_error("CMBlockBufferCreateWithMemoryBlock", status));
    }

    let timing = CMSampleTimingInfo {
        duration: CMTime::make(1, 30),
        presentation_time_stamp: stamp,
        decode_time_stamp: CMTime::invalid(),
    };

    let mut sample_buf: sys::CMSampleBufferRef = std::ptr::null_mut();
    let status = unsafe {
        (vt.cm_sample_create_ready)(
            std::ptr::null_mut(),
            block_buf,
            fmt_desc, // must match the session's format description
            1,        // num samples
            1,        // num timing entries
            &timing,
            1,
            &avcc_len,
            &mut sample_buf,
        )
    };

    unsafe { (vt.cf_release)(block_buf) };

    if status != K_OS_STATUS_NO_ERROR {
        return Err(vt_error("CMSampleBufferCreateReady", status));
    }

    // No decode flags: the picture is delivered (in decode order) before
    // this call returns; display ordering is the decoder's own job.
    let dec_status = unsafe {
        (vt.vt_decomp_decode)(
            session,
            sample_buf,
            0,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
        )
    };

    unsafe { (vt.cf_release)(sample_buf) };

    Ok(dec_status)
}

// Minimal libc shim — just malloc/free.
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

// ─────────────────────────── Output re-ordering ──────────────────────────────

/// What the decoder knows about a submitted access unit while VideoToolbox
/// holds it.
#[derive(Clone, Copy, Debug)]
struct Submitted {
    /// Coded-video-sequence number (bumped where the order count starts
    /// over: IDR, MMCO 5, an IRAP that starts a sequence) — pictures of
    /// an earlier sequence always come out first.
    period: u64,
    /// Picture order count within the sequence (`None`: the slice header
    /// could not be read — the picture is emitted in decode order).
    poc: Option<i64>,
    /// The packet's presentation timestamp, handed back on the frame.
    pts: Option<i64>,
}

/// A decoded picture waiting for its turn in display order.
struct Held {
    period: u64,
    poc: i64,
    seq: i64,
    frame: Picture,
    shape: Shape,
}

/// A first field on hold until the next picture tells whether it is the
/// other field of the same frame.
struct FirstField {
    field: CodedField,
    nals: Vec<Vec<u8>>,
    info: Submitted,
    random_access: bool,
}

/// What to do with H.264 streams that allow field coding
/// (`options["interlaced"]`, see the module docs).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum InterlacedPolicy {
    /// Whatever decoder VideoToolbox picks, its own software included.
    Any,
    /// The video chip or no session at all.
    HardwareOnly,
}

/// Parse `options["interlaced"]`. Unknown input keeps the default.
fn parse_interlaced_policy(opt: &str) -> Option<InterlacedPolicy> {
    match opt.trim().to_ascii_lowercase().as_str() {
        "any" | "default" => Some(InterlacedPolicy::Any),
        "hardware" | "hardware_only" | "hw" => Some(InterlacedPolicy::HardwareOnly),
        _ => None,
    }
}

/// `InvalidData` for a parameter set the stream syntax rules out.
fn invalid_parameter_set(codec: NalCodec, what: &str, e: &BitstreamError) -> Error {
    Error::invalid(format!("videotoolbox: {} {what}: {e}", codec.id()))
}

/// Check one SPS NAL unit against the stream syntax, without calling
/// the OS. A set that is truncated or carries an out-of-range syntax
/// element is `InvalidData`. A set the parser declines only because it
/// uses a tool the parser does not model is passed on — VideoToolbox is
/// the judge of what it can decode.
fn validate_sps(codec: NalCodec, sps: &[u8]) -> Result<()> {
    match sps_facts(codec, sps) {
        Ok(_) | Err(BitstreamError::Unsupported(_)) => Ok(()),
        Err(e) => Err(invalid_parameter_set(codec, "sequence parameter set", &e)),
    }
}

/// Output picture size an SPS NAL unit (header included) describes:
/// the coded size minus the H.264 frame-cropping rectangle
/// (§7.4.2.1.1, eq. 7-19 … 7-22) or the H.265 / H.266 conformance
/// window (§7.4.3.2.1, §7.4.3.4). `None` when the SPS does not parse.
#[doc(hidden)]
pub fn sps_output_size(codec: NalCodec, nal: &[u8]) -> Option<(u32, u32)> {
    sps_facts(codec, nal).ok()?.size
}

/// Check the sequence parameter sets of `ps` against the stream syntax
/// (`oxideav-bitstream`), without calling the OS: `InvalidData` for the
/// first one the syntax rules out.
#[doc(hidden)]
pub fn validate_param_sets(codec: NalCodec, ps: &ParamSets) -> Result<()> {
    ps.sets[1]
        .iter()
        .try_for_each(|sps| validate_sps(codec, sps))
}

// ─────────────────────────── Shared NAL-stream decoder ───────────────────────

/// The H.264 / HEVC / VVC decoder core (see the module docs).
pub struct NalVtDecoder {
    codec: NalCodec,
    codec_id: CodecId,
    session: sys::VTDecompressionSessionRef,
    /// Retained format description — used to create CMSampleBuffers.
    fmt_desc: sys::CMVideoFormatDescriptionRef,
    state: Arc<Mutex<CallbackState>>,
    /// Every parameter set of the base layer (from extradata, then the
    /// stream), by kind and id.
    params: ParameterSetStore,
    /// Bumped when `params`, or the SPS at their head, changes.
    params_version: u64,
    /// `params_version` the live session was created (or last accepted a
    /// format description) at.
    session_version: u64,
    /// Id of the SPS the last picture refers to: it goes first in the
    /// format description, where CoreMedia takes the picture size from.
    active_sps: Option<u8>,
    /// `lengthSizeMinusOne + 1` of the configuration record, when the
    /// container gave one.
    length_size: Option<usize>,
    /// The container's `vvcC` record, for as long as `params` is what it
    /// holds: it also states profile, tier and level.
    vvcc: Option<Vec<u8>>,
    /// Label of the delivered frames, once negotiated.
    target: Option<PixelFormat>,
    /// Container-declared label (takes precedence over the SPS layout
    /// while the stream keeps the layout it started with).
    declared: Option<PixelFormat>,
    /// SPS layout of the first negotiation (`Some(None)`: negotiated
    /// without a readable layout).
    first_layout: Option<Option<PixelFormat>>,
    /// SPS layout `target` was negotiated for.
    target_layout: Option<PixelFormat>,
    /// Colour signal of the active SPS. Its range picks between the
    /// video- and full-range flavours of the requested pixel format, so
    /// the samples come out as coded, not rescaled.
    color: ColorSignal,
    /// `kCVPixelFormatType_*` requested for `target`.
    request: Option<u32>,
    /// Stream parser: picture boundaries and order counts.
    front: Front,
    /// Submitted access units VideoToolbox has not returned yet, by stamp.
    pending: HashMap<i64, Submitted>,
    /// A field whose frame may not be complete yet.
    first_field: Option<FirstField>,
    /// Decoded pictures waiting for display order, sorted by
    /// `(period, poc, seq)`.
    held: Vec<Held>,
    /// Current coded-video-sequence number.
    period: u64,
    /// Reorder depth of the active SPS, and whether the stream states it.
    depth: usize,
    depth_is_exact: bool,
    /// A session was lost: pictures up to the next random-access point
    /// refer to ones only it had, and are passed over.
    resync: bool,
    /// Latest packet `dts`, once the container has shown a real decode
    /// timeline (`dts < pts` on some packet) — a held picture whose
    /// `pts` is at or before it is due.
    latest_dts: Option<i64>,
    dts_timeline: bool,
    next_seq: i64,
    output_queue: VecDeque<(Picture, Shape)>,
    flushed: bool,
    /// The consumer listed `CV_PIXEL_BUFFER_SURFACE`: pictures leave as
    /// the buffers VideoToolbox decoded them into.
    surfaces: bool,
    /// Hardware-acceleration policy from `options["hardware"]`.
    hw_mode: Option<HardwareMode>,
    /// `options["interlaced"]`.
    interlaced: InterlacedPolicy,
    /// Stream-level output description and its change generation.
    shape: ShapeTracker,
}

unsafe impl Send for NalVtDecoder {}

impl NalVtDecoder {
    /// Construct for `codec`. Fails with `Unsupported` when the framework
    /// cannot be loaded or the container declares a pixel format
    /// VideoToolbox cannot deliver (the registry then falls back to the
    /// pure-Rust decoder), and with `InvalidData` when the container's
    /// parameter sets are ruled out by the stream syntax.
    pub fn make(codec: NalCodec, params: &CodecParameters) -> Result<Box<dyn Decoder>> {
        sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;
        let declared = params.pixel_format;
        if let Some(pf) = declared
            && pixbuf::request_for_label(pf, false).is_none()
        {
            return Err(Error::unsupported(format!(
                "videotoolbox: cannot deliver {} frames as {pf:?}",
                codec.id()
            )));
        }
        let surfaces = params.accepts_surface(CV_PIXEL_BUFFER_SURFACE);
        let mut dec = NalVtDecoder {
            codec,
            codec_id: params.codec_id.clone(),
            session: std::ptr::null_mut(),
            fmt_desc: std::ptr::null_mut(),
            state: CallbackState::new(surfaces),
            params: ParameterSetStore::new(codec.syntax()),
            params_version: 0,
            session_version: 0,
            active_sps: None,
            length_size: None,
            vvcc: None,
            target: None,
            declared,
            first_layout: None,
            target_layout: None,
            color: ColorSignal::unspecified(),
            request: None,
            front: Front::new(codec),
            pending: HashMap::new(),
            first_field: None,
            held: Vec::new(),
            period: 0,
            depth: 16,
            depth_is_exact: false,
            resync: false,
            latest_dts: None,
            dts_timeline: false,
            next_seq: 0,
            output_queue: VecDeque::new(),
            flushed: false,
            surfaces,
            hw_mode: params.options.get("hardware").and_then(parse_hardware_mode),
            interlaced: params
                .options
                .get("interlaced")
                .and_then(parse_interlaced_policy)
                .unwrap_or(InterlacedPolicy::Any),
            shape: ShapeTracker::new(params.codec_id.clone()),
        };
        if let Some(ps) = ParamSets::from_extradata(codec, &params.extradata) {
            dec.length_size = ps.length_size;
            for nal in ps.iter() {
                dec.front.ingest(nal);
                dec.file_parameter_set(nal)?;
            }
            // Filing dropped the record; the sets are its own.
            dec.vvcc = ps.vvcc;
            // With a configuration record the session can be built now,
            // so `output_params` is known before the first packet.
            dec.ensure_session()?;
        }
        Ok(Box::new(dec))
    }

    /// File a parameter-set NAL unit under its id: it replaces the one
    /// that was there. Pictures may switch between the sets a stream has
    /// sent at any time, so all of them stay. A set whose id cannot be
    /// read or is outside the range of the standard, or one above the
    /// store's size limit, is `InvalidData` and is not kept.
    fn file_parameter_set(&mut self, nal: &[u8]) -> Result<()> {
        match self.params.file(nal) {
            Ok(filed) => {
                if filed.changed() {
                    self.params_version += 1;
                    self.vvcc = None;
                }
                Ok(())
            }
            Err(e) => Err(invalid_parameter_set(self.codec, "parameter set", &e)),
        }
    }

    /// `true` for an SPS NAL unit the store does not hold.
    fn is_new_sps(&self, nal: &[u8]) -> bool {
        self.codec.parameter_set_kind(nal) == Some(ParameterSetKind::Sps)
            && !self
                .params
                .iter(ParameterSetKind::Sps)
                .any(|held| held == nal)
    }

    /// The SPS at the head of the format description: the one the last
    /// picture refers to, else the one with the lowest id.
    fn active_sps(&self) -> Option<&[u8]> {
        self.active_sps
            .and_then(|id| self.params.get(ParameterSetKind::Sps, id))
            .or_else(|| self.params.iter(ParameterSetKind::Sps).next())
    }

    /// Put the SPS a picture refers to first: that is the one CoreMedia
    /// takes the picture size from.
    fn activate_sps(&mut self, id: u8) {
        if self.params.get(ParameterSetKind::Sps, id).is_none() {
            return;
        }
        let before = self.active_sps().map(<[u8]>::as_ptr);
        self.active_sps = Some(id);
        if self.active_sps().map(<[u8]>::as_ptr) != before {
            self.params_version += 1;
        }
    }

    /// The stored parameter sets in the order the format description
    /// takes them: VPS, SPS (the active one first), PPS.
    fn parameter_sets(&self) -> Vec<&[u8]> {
        let mut sets: Vec<&[u8]> = self.params.iter(ParameterSetKind::Vps).collect();
        match self.active_sps {
            Some(id) => sets.extend(self.params.iter_with_first(ParameterSetKind::Sps, id)),
            None => sets.extend(self.params.iter(ParameterSetKind::Sps)),
        }
        sets.extend(self.params.iter(ParameterSetKind::Pps));
        sets
    }

    /// Negotiate the output label: the container's declaration (while the
    /// stream keeps the layout it started with), else the layout the
    /// active SPS describes, else 8-bit 4:2:0. Re-negotiated only when
    /// the SPS changes its layout or range.
    fn negotiate_target(&mut self) -> Result<()> {
        let facts = self
            .active_sps()
            .and_then(|sps| sps_facts(self.codec, sps).ok());
        let sps_label = facts.and_then(|f| f.label);
        let color = facts.map_or(self.color, |f| f.color);
        let same_range = color.range == self.color.range;
        self.color = color;
        if self.target.is_some()
            && same_range
            && (sps_label == self.target_layout || sps_label.is_none())
        {
            return Ok(());
        }
        let first = *self.first_layout.get_or_insert(sps_label);
        let declared = self
            .declared
            .filter(|_| sps_label.is_none() || sps_label == first);
        let label = declared.or(sps_label).unwrap_or(PixelFormat::Yuv420P);
        let full_range = color.range == ColorRange::Full
            || label.implied_color_range() == Some(ColorRange::Full);
        let (request, _) = pixbuf::request_for_label(label, full_range).ok_or_else(|| {
            Error::unsupported(format!(
                "videotoolbox: cannot deliver {} frames as {label:?} (stream layout)",
                self.codec.id()
            ))
        })?;
        self.target = Some(label);
        self.target_layout = sps_label;
        self.request = Some(request);
        Ok(())
    }

    /// Output size the active SPS describes.
    fn active_size(&self) -> Option<(u32, u32)> {
        self.active_sps()
            .and_then(|sps| sps_output_size(self.codec, sps))
    }

    /// State the output description the active parameter sets predict
    /// (only effective until the first frame has been returned).
    fn predict_shape(&mut self) {
        let size = self.active_size();
        self.shape.predict(
            size.map(|s| s.0),
            size.map(|s| s.1),
            self.target,
            self.color,
        );
    }

    /// `vvcC` box body (version / flags word, then the record): the
    /// container's record, or one built from the parameter sets. Either
    /// way it announces the 4-byte lengths samples are re-framed with.
    fn vvcc_atom(&self) -> Result<Vec<u8>> {
        const LENGTH_SIZE_MINUS_ONE: u8 = 3 << 1;
        let mut record = match &self.vvcc {
            Some(record) => record.clone(),
            None => build_vvcc(&self.parameter_sets())
                .map_err(|e| invalid_parameter_set(self.codec, "configuration record", &e))?,
        };
        if let Some(first) = record.first_mut() {
            *first |= LENGTH_SIZE_MINUS_ONE;
        }
        record.splice(..0, [0; 4]);
        Ok(record)
    }

    /// The format description of the stored parameter sets (owned by the
    /// caller).
    fn create_format_description(
        &self,
        vt: &sys::Vtable,
    ) -> Result<sys::CMVideoFormatDescriptionRef> {
        let all = self.parameter_sets();
        let param_ptrs: Vec<*const u8> = all.iter().map(|v| v.as_ptr()).collect();
        let param_sizes: Vec<usize> = all.iter().map(|v| v.len()).collect();

        let mut fmt_desc: sys::CMVideoFormatDescriptionRef = std::ptr::null_mut();
        let (call, st) = match self.codec {
            NalCodec::H264 => (
                "CMVideoFormatDescriptionCreateFromH264ParameterSets",
                unsafe {
                    (vt.cm_fmt_from_h264_params)(
                        std::ptr::null_mut(),
                        param_ptrs.len(),
                        param_ptrs.as_ptr(),
                        param_sizes.as_ptr(),
                        4,
                        &mut fmt_desc,
                    )
                },
            ),
            NalCodec::Hevc => (
                "CMVideoFormatDescriptionCreateFromHEVCParameterSets",
                unsafe {
                    (vt.cm_fmt_from_hevc_params)(
                        std::ptr::null_mut(),
                        param_ptrs.len(),
                        param_ptrs.as_ptr(),
                        param_sizes.as_ptr(),
                        4,
                        std::ptr::null_mut(),
                        &mut fmt_desc,
                    )
                },
            ),
            // CoreMedia has no VVC counterpart of the two above.
            NalCodec::Vvc => {
                let Some(size) = self.active_size() else {
                    return Err(Error::unsupported(
                        "videotoolbox: h266 SPS states no picture size",
                    ));
                };
                let atom = self.vvcc_atom()?;
                return blob::create_video_format_description(
                    vt,
                    blob::K_CM_VIDEO_CODEC_TYPE_VVC,
                    size,
                    Some(("vvcC", atom.as_slice())),
                );
            }
        };
        if st != K_OS_STATUS_NO_ERROR {
            return Err(match cm_format_error(call, st) {
                // The sets passed the syntax check, so a "bad
                // description" answer here is this system declining
                // them, not proof the stream is broken: another decoder
                // gets to try.
                Error::InvalidData(msg) => Error::unsupported(format!(
                    "{msg} (parameter sets are syntactically valid; \
                     VideoToolbox does not take them)"
                )),
                e => e,
            });
        }
        Ok(fmt_desc)
    }

    /// Whether the session is to be opened on the video chip or not at
    /// all: `options["interlaced"] = "hardware"` and an H.264 stream that
    /// allows field coding. Only before anything was decoded, as a
    /// pipeline cannot change decoder later. `options["hardware"]` wins
    /// over this.
    fn hardware_or_nothing(&self) -> bool {
        self.interlaced == InterlacedPolicy::HardwareOnly
            && self.codec == NalCodec::H264
            && self.hw_mode.is_none()
            && self.next_seq == 0
            && self
                .active_sps()
                .and_then(|sps| sps_facts(self.codec, sps).ok())
                .is_some_and(|f| f.field_coding)
    }

    /// Have a session that decodes with the stored parameter sets.
    fn ensure_session(&mut self) -> Result<()> {
        if !self.params.is_complete() {
            return Ok(());
        }
        let live = !self.session.is_null();
        if live && self.session_version == self.params_version {
            return Ok(());
        }
        // Refuse sets the stream syntax itself rules out before the OS
        // sees them (typed, and the same answer on every host).
        self.params
            .iter(ParameterSetKind::Sps)
            .try_for_each(|sps| validate_sps(self.codec, sps))?;
        let vt = sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;
        let fmt_desc = self.create_format_description(vt)?;
        if live {
            // Pictures of the old sets leave under the old description.
            unsafe { (vt.vt_decomp_wait)(self.session) };
            self.pull_frames();
        }
        let request_before = self.request;
        if let Err(e) = self.negotiate_target() {
            unsafe { (vt.cf_release)(fmt_desc) };
            return Err(e);
        }
        if live {
            // The decoder can often take new sets in its stride. Keeping
            // the session matters beyond its cost: a PPS may arrive in
            // the middle of a sequence, and a new session would not have
            // the pictures the next one refers to.
            let accepted = self.request == request_before
                && unsafe { (vt.vt_decomp_can_accept)(self.session, fmt_desc) } != 0;
            if accepted {
                unsafe { (vt.cf_release)(self.fmt_desc) };
                self.fmt_desc = fmt_desc;
                self.session_version = self.params_version;
                return Ok(());
            }
            self.teardown_session();
        }

        let request = self.request.unwrap_or(pixbuf::FOURCC_420V);
        let hardware_or_nothing = self.hardware_or_nothing();
        let hw_mode = if hardware_or_nothing {
            Some(HardwareMode::Require)
        } else {
            self.hw_mode
        };
        let session = match create_vt_session(
            vt,
            fmt_desc,
            request,
            &self.state,
            hw_mode,
            self.surfaces,
        ) {
            Ok(s) => s,
            Err(e) => {
                unsafe { (vt.cf_release)(fmt_desc) };
                return Err(if hardware_or_nothing {
                    Error::unsupported(format!(
                        "videotoolbox: no hardware decoder takes this interlaced H.264 stream ({e})"
                    ))
                } else {
                    e
                });
            }
        };

        // The session retains fmt_desc; keep the creation reference as
        // our own (released in `teardown_session` / `Drop`).
        self.session = session;
        self.fmt_desc = fmt_desc;
        self.session_version = self.params_version;
        self.predict_shape();

        Ok(())
    }

    /// Decode one access unit on the live session. Returns the status of
    /// the call, or the one its callback got when that says the session
    /// is lost; other callback errors stay with [`Self::take_error`].
    fn decode_unit(&mut self, nals: &[&[u8]], info: Submitted) -> Result<sys::OSStatus> {
        let vt = sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;
        let seq = self.next_seq;
        self.next_seq += 1;
        self.pending.insert(seq, info);
        // Forget stamps VideoToolbox never answered (dropped pictures).
        if self.pending.len() > 64 {
            let floor = seq - 64;
            self.pending.retain(|&k, _| k > floor);
        }
        let status = submit_access_unit(
            vt,
            self.session,
            self.fmt_desc,
            nals,
            CMTime::make(seq, SEQ_TIMESCALE),
        )?;
        let lost = self.state.lock().ok().and_then(|mut g| g.lost.take());
        Ok(lost.unwrap_or(status))
    }

    /// Decode one frame (or an unpaired field), replacing a session the
    /// system took away.
    fn decode_picture(
        &mut self,
        nals: &[&[u8]],
        info: Submitted,
        random_access: bool,
    ) -> Result<()> {
        // (Re)build the session on first use and on parameter-set change.
        self.ensure_session()?;
        if self.session.is_null() {
            // VCL data before any parameter set: nothing to decode with.
            return Ok(());
        }
        let mut status = self.decode_unit(nals, info)?;
        if sys::is_session_lost(status) {
            // The system took the session away (sleep, a decoder
            // service restart). A picture decoding can start at gets
            // a new one right now; any other waits for the next that
            // does, and this error tells why there is a gap.
            self.teardown_session();
            self.resync = true;
            if random_access {
                self.ensure_session()?;
                status = self.decode_unit(nals, info)?;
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
        Ok(())
    }

    /// Decode the first field on hold by itself: the other field of its
    /// frame is not coming.
    fn decode_first_field(&mut self) -> Result<()> {
        let Some(first) = self.first_field.take() else {
            return Ok(());
        };
        let nals: Vec<&[u8]> = first.nals.iter().map(Vec::as_slice).collect();
        self.decode_picture(&nals, first.info, first.random_access)
    }

    /// Invalidate and release the live session. Decoding is synchronous,
    /// so its pictures are already with the callback state.
    fn teardown_session(&mut self) {
        if self.session.is_null() {
            return;
        }
        if let Ok(vt) = sys::vtable() {
            unsafe {
                // The callback writes to `self.state` through a plain
                // pointer: let the last one return first. Apple does not
                // say whether invalidating waits for them.
                (vt.vt_decomp_wait)(self.session);
                // Per VTDecompressionSession.h: invalidate to tear it
                // down, then CFRelease the object reference (a session
                // is a CF object; invalidating alone leaks it).
                (vt.vt_decomp_invalidate)(self.session);
                (vt.cf_release)(self.session);
                if !self.fmt_desc.is_null() {
                    (vt.cf_release)(self.fmt_desc);
                }
            }
        }
        self.session = std::ptr::null_mut();
        self.fmt_desc = std::ptr::null_mut();
    }

    /// Move the callback's pictures into the hold buffer (converted into
    /// the negotiated target label, matched to their submission
    /// metadata), then release whatever is due in display order.
    fn pull_frames(&mut self) {
        let mut arrived: Vec<Delivered> = Vec::new();
        if let Ok(mut g) = self.state.lock() {
            arrived.extend(g.frames.drain(..));
        }
        for (f, native, (width, height), seq) in arrived {
            let target = self.target.unwrap_or(native);
            let Some(mut frame) = Picture::deliver(f, native, target, self.color) else {
                if let Ok(mut g) = self.state.lock() {
                    g.error = Some(Error::unsupported(format!(
                        "VideoToolbox delivered {native:?} frames but the stream is labelled {target:?}"
                    )));
                }
                continue;
            };
            let shape = Shape {
                width,
                height,
                pixel_format: target,
                color: self.color,
            };
            let seq = seq.unwrap_or(-1);
            let meta = self.pending.remove(&seq).unwrap_or(Submitted {
                period: self.period,
                poc: None,
                pts: None,
            });
            frame.set_pts(meta.pts);
            match meta.poc {
                Some(poc) => {
                    let at = self
                        .held
                        .partition_point(|h| (h.period, h.poc, h.seq) <= (meta.period, poc, seq));
                    self.held.insert(
                        at,
                        Held {
                            period: meta.period,
                            poc,
                            seq,
                            frame,
                            shape,
                        },
                    );
                }
                // Unreadable slice header: decode order, ahead of nothing.
                None => {
                    self.release(usize::MAX);
                    self.output_queue.push_back((frame, shape));
                }
            }
        }
        self.release_due();
    }

    /// Release held pictures that are due: those of an earlier coded
    /// video sequence, those beyond the reorder depth, and those the
    /// container's decode timeline proves due: presented at or before
    /// the latest decode time. That last rule cuts the delay when the
    /// depth is only the bound of the level; it is not used when the
    /// stream states its depth, because it relies on `pts >= dts`, which
    /// files with signed composition offsets do not keep.
    fn release_due(&mut self) {
        while self.held.first().is_some_and(|h| h.period < self.period) {
            self.release(1);
        }
        if self.held.len() > self.depth {
            let n = self.held.len() - self.depth;
            self.release(n);
        }
        if let (true, false, Some(dts)) = (self.dts_timeline, self.depth_is_exact, self.latest_dts)
        {
            while self
                .held
                .first()
                .and_then(|h| h.frame.pts())
                .is_some_and(|pts| pts <= dts)
            {
                self.release(1);
            }
        }
    }

    /// Release up to `n` held pictures (the lowest order counts first).
    fn release(&mut self, n: usize) {
        let n = n.min(self.held.len());
        for h in self.held.drain(..n) {
            self.output_queue.push_back((h.frame, h.shape));
        }
    }

    /// Error recorded by the output callback since the last check
    /// (taken, so one bad access unit does not latch the session).
    fn take_error(&self) -> Option<Error> {
        self.state.lock().ok().and_then(|mut g| g.error.take())
    }
}

impl Drop for NalVtDecoder {
    fn drop(&mut self) {
        self.teardown_session();
    }
}

impl Decoder for NalVtDecoder {
    fn codec_id(&self) -> &CodecId {
        &self.codec_id
    }

    fn send_packet(&mut self, packet: &Packet) -> Result<()> {
        self.flushed = false;

        if let Some(e) = self.take_error() {
            return Err(e);
        }

        if let (Some(pts), Some(dts)) = (packet.pts, packet.dts) {
            if dts < pts {
                self.dts_timeline = true;
            }
            self.latest_dts = Some(dts);
        }

        let nals = packet_nals(&packet.data, self.length_size);
        if nals.is_empty() && !packet.data.is_empty() && !starts_with_start_code(&packet.data) {
            return Err(Error::invalid(format!(
                "videotoolbox: {} packet is neither Annex B nor length-prefixed NAL units",
                self.codec.id()
            )));
        }

        // The first failure of the packet. What follows it is still
        // walked: the stream parser and the parameter-set store stay in
        // step, and a picture that fails does not cost the next one.
        let mut failed = Ok(());
        // Only the first picture of a packet carries the packet's PTS;
        // further pictures in the same packet (Annex-B streams handed
        // over in bulk) have none.
        let mut packet_pts = packet.pts;
        let mut units = Units::new(nals);
        while let Some(unit) = units.next(&mut self.front, self.resync) {
            let mut vcl: Vec<&[u8]> = Vec::with_capacity(unit.nals.len());
            for &(parameter_set, nal) in &unit.nals {
                if !parameter_set {
                    vcl.push(nal);
                    continue;
                }
                // A new SPS comes with a new sequence, not between the
                // fields of a frame.
                if self.is_new_sps(nal) {
                    failed = failed.and(self.decode_first_field());
                }
                failed = failed.and(self.file_parameter_set(nal));
            }
            let Some(picture) = unit.picture else {
                // No coded picture here (parameter sets / SEI / AUD only).
                continue;
            };
            let pts = packet_pts.take();

            // Order count and sequence bookkeeping, for skipped pictures
            // too: later ones count from them.
            let order = picture.order;
            if let Some(order) = order {
                self.activate_sps(order.sps_id);
                if order.starts_sequence {
                    self.period += 1;
                }
                (self.depth, self.depth_is_exact) = (order.depth, order.depth_is_exact);
            }
            let poc = order.map(|o| o.count);
            let field = order.and_then(|o| o.field);

            // A frame coded as two fields is still one frame for
            // VideoToolbox: both pictures go in one sample, and one image
            // buffer comes back.
            if let Some(first) = &self.first_field
                && field.is_some_and(|f| first.field.is_completed_by(&f))
                && let Some(mut first) = self.first_field.take()
            {
                // §8.2.1: the lower of the two field counts.
                first.info.poc = first.info.poc.zip(poc).map(|(a, b)| a.min(b));
                let mut nals: Vec<&[u8]> = first.nals.iter().map(Vec::as_slice).collect();
                // One sample, so no access unit delimiter half way.
                vcl.retain(|nal| self.codec.nal_type(nal) != Some(h264::NAL_TYPE_AUD));
                nals.append(&mut vcl);
                failed = failed.and(self.decode_picture(&nals, first.info, first.random_access));
                continue;
            }
            // Its error must not cost the current picture.
            failed = failed.and(self.decode_first_field());

            if (self.resync && !picture.random_access) || order.is_some_and(|o| o.skip) {
                continue;
            }
            let info = Submitted {
                period: self.period,
                poc,
                pts,
            };
            if let Some(field) = field {
                self.first_field = Some(FirstField {
                    field,
                    nals: vcl.iter().map(|n| n.to_vec()).collect(),
                    info,
                    random_access: picture.random_access,
                });
                continue;
            }
            failed = failed.and(self.decode_picture(&vcl, info, picture.random_access));
        }

        self.pull_frames();
        failed
    }

    fn receive_frame(&mut self) -> Result<Frame> {
        if let Some(&(_, shape)) = self.output_queue.front() {
            if self.shape.announce(shape)
                && let Some(p) = self.shape.params()
            {
                return Ok(Frame::StreamParams(Box::new(p)));
            }
            if let Some((f, _)) = self.output_queue.pop_front() {
                return Ok(f.into_frame());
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
        let last_field = self.decode_first_field();
        if !self.session.is_null()
            && let Ok(vt) = sys::vtable()
        {
            // Barrier: waits for every outstanding callback.
            unsafe { (vt.vt_decomp_wait)(self.session) };
        }
        self.pull_frames();
        self.release(usize::MAX);
        self.flushed = true;
        if let Some(e) = self.take_error() {
            return Err(e);
        }
        last_field
    }

    fn reset(&mut self) -> Result<()> {
        // Drop in-flight and queued output; keep the parameter sets and
        // the session (the next packet decodes from a fresh random-access
        // point).
        if !self.session.is_null()
            && let Ok(vt) = sys::vtable()
        {
            unsafe { (vt.vt_decomp_wait)(self.session) };
        }
        if let Ok(mut g) = self.state.lock() {
            g.frames.clear();
            g.error = None;
        }
        self.pending.clear();
        self.first_field = None;
        self.held.clear();
        self.output_queue.clear();
        self.period += 1;
        self.latest_dts = None;
        // A stream parser without history, with the sets the store has.
        self.front = Front::new(self.codec);
        for kind in ParameterSetKind::ALL {
            for nal in self.params.iter(kind) {
                self.front.ingest(nal);
            }
        }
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

// ─────────────────────────── Historical factories ────────────────────────────

/// H.264 decoder factory (kept as a type for the historical API; the
/// implementation is [`NalVtDecoder`]).
pub struct H264VtDecoder;

impl H264VtDecoder {
    pub fn make(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
        NalVtDecoder::make(NalCodec::H264, params)
    }
}

/// VVC (H.266) decoder factory.
pub(crate) fn make_vvc(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
    if params.width.unwrap_or(0) == 0 || params.height.unwrap_or(0) == 0 {
        return Err(Error::invalid(
            "VVC decoder requires width/height in CodecParameters",
        ));
    }
    NalVtDecoder::make(NalCodec::Vvc, params)
}

/// HEVC decoder factory (kept as a type for the historical API; the
/// implementation is [`NalVtDecoder`]).
pub struct HevcVtDecoder;

impl HevcVtDecoder {
    pub fn make(params: &CodecParameters) -> Result<Box<dyn Decoder>> {
        NalVtDecoder::make(NalCodec::Hevc, params)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const H264: &[u8] = include_bytes!(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/x264_48x32_12f.h264"
    ));

    #[test]
    fn interlaced_policy_option() {
        use InterlacedPolicy::*;
        assert_eq!(parse_interlaced_policy("hardware"), Some(HardwareOnly));
        assert_eq!(
            parse_interlaced_policy(" Hardware_Only "),
            Some(HardwareOnly)
        );
        assert_eq!(parse_interlaced_policy("any"), Some(Any));
        assert_eq!(parse_interlaced_policy("sometimes"), None);
    }

    /// Sets the syntax rules out are `InvalidData`; the output size
    /// comes from the same parse.
    #[test]
    fn parameter_sets_are_checked_against_the_syntax() {
        let ps = ParamSets::from_extradata(NalCodec::H264, H264).expect("in-band sets");
        assert!(validate_param_sets(NalCodec::H264, &ps).is_ok());
        assert_eq!(
            sps_output_size(NalCodec::H264, &ps.sets[1][0]),
            Some((48, 32))
        );
        let mut cut = ps.clone();
        cut.sets[1][0].truncate(2);
        assert!(matches!(
            validate_param_sets(NalCodec::H264, &cut),
            Err(Error::InvalidData(_))
        ));
        assert_eq!(sps_output_size(NalCodec::H264, &cut.sets[1][0]), None);
    }
}
