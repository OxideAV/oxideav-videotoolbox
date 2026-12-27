//! Decoded pictures handed out as the `CVPixelBuffer` VideoToolbox
//! decoded them into, instead of a copy.
//!
//! # For the consumer
//!
//! Every decoder of this crate copies its pictures into
//! [`VideoFrame`]s unless the parameters it is built from list
//! [`CV_PIXEL_BUFFER_SURFACE`] in
//! [`CodecParameters::accepted_surfaces`](oxideav_core::CodecParameters::accepted_surfaces).
//! When they do, `receive_frame` returns each picture as a
//! [`Frame::Surface`] whose buffer is a
//! [`PixelBufferSurface`]: one retained reference to the
//! `CVPixelBufferRef` the decompression session produced.
//!
//! * [`SurfaceFrame::raw_handle`](oxideav_core::SurfaceFrame::raw_handle)
//!   is that `CVPixelBufferRef`, **borrowed**: valid while the frame
//!   (or a clone) lives. Call `CFRetain` / `CVPixelBufferRetain` on it
//!   to keep the buffer longer, and balance that with your own release.
//! * [`SurfaceFrame::to_video_frame`](oxideav_core::SurfaceFrame::to_video_frame)
//!   reads the picture back through the same conversion the copying
//!   path uses, so it yields byte for byte the `VideoFrame` the decoder
//!   would have returned (planar, tightly packed, in the stream's
//!   [`PixelFormat`]).
//! * [`PixelBufferSurface::from_frame`] gives what a renderer needs to
//!   bind the buffer without reading it: the `kCVPixelFormatType_*`
//!   code, the picture size, the plane layout, the `IOSurfaceRef`
//!   behind it and the stream's colour signal. A consumer that does not
//!   link this crate asks CoreVideo the same questions through the raw
//!   handle.
//!
//! The buffer's native layout is VideoToolbox's, not the read-back's:
//! bi-planar (luma, then interleaved chroma) where the read-back is
//! three planes, and 10-bit samples in the high bits of 16-bit words
//! where the read-back has them in the low bits.
//!
//! Sessions that hand out their buffers are created with
//! `kCVPixelBufferMetalCompatibilityKey` so the buffers can be bound as
//! Metal textures; this crate does no Metal work itself.
//!
//! # A held surface pins a decoder buffer
//!
//! VideoToolbox recycles a `CVPixelBuffer` once nobody holds it. Every
//! surface kept alive is one buffer the session cannot reuse and has to
//! replace with a fresh allocation ([`PixelBufferSurface::pinned_bytes`]
//! is its size). Keep few, and release them in step with presentation.
//! Dropping the last clone of the frame releases the reference, once;
//! a surface may outlive the decoder that produced it.

use std::any::Any;
use std::ffi::c_void;

use oxideav_core::{
    ColorSignal, Error, Frame, PixelFormat, Result, SurfaceBuffer, SurfaceFrame, SurfaceKind,
    VideoFrame,
};

use crate::pixbuf;
use crate::sys::{self, K_CV_PIXEL_BUFFER_LOCK_FLAGS_READ_ONLY};

/// The surface kind of this crate's decoders: the handle is a CoreVideo
/// `CVPixelBufferRef`, borrowed from the frame (see the
/// [module docs](self)). A consumer that does not link this crate asks
/// for the same kind with `SurfaceKind::new("cv-pixel-buffer")`.
pub const CV_PIXEL_BUFFER_SURFACE: SurfaceKind = SurfaceKind::new("cv-pixel-buffer");

/// One owned reference to a `CVPixelBuffer` (released on drop).
pub(crate) struct Retained(sys::CVPixelBufferRef);

// SAFETY: a CVPixelBuffer is a thread-safe CoreFoundation object:
// retain / release are atomic, the property getters used here are
// read-only on an immutable description, and base-address locks with
// the read-only flag may be held from several threads at once.
unsafe impl Send for Retained {}
unsafe impl Sync for Retained {}

impl Retained {
    /// Take a reference to `buffer`.
    ///
    /// # Safety
    /// `buffer` must be a valid, non-null `CVPixelBufferRef`.
    pub(crate) unsafe fn retain(vt: &sys::Vtable, buffer: sys::CVPixelBufferRef) -> Self {
        unsafe { (vt.cf_retain)(buffer as sys::CFTypeRef) };
        Self(buffer)
    }
}

impl Drop for Retained {
    fn drop(&mut self) {
        // The vtable loaded when the reference was taken; it stays
        // loaded for the life of the process.
        if let Ok(vt) = sys::vtable() {
            // SAFETY: `self.0` is the reference `retain` took, given up
            // here and nowhere else.
            unsafe { (vt.cf_release)(self.0 as sys::CFTypeRef) };
        }
    }
}

/// Lock `buffer` read-only, convert it into a planar frame (see
/// [`pixbuf::pixel_buffer_to_frame`]) and unlock it. The one conversion
/// both the copying path and a surface's read-back go through.
///
/// # Safety
/// `buffer` must be a valid `CVPixelBufferRef`.
pub(crate) unsafe fn copy_out(
    vt: &sys::Vtable,
    buffer: sys::CVPixelBufferRef,
) -> Result<(VideoFrame, PixelFormat, (u32, u32))> {
    let ret = unsafe { (vt.cv_pb_lock)(buffer, K_CV_PIXEL_BUFFER_LOCK_FLAGS_READ_ONLY) };
    if ret != 0 {
        return Err(crate::encoder::vt_decode_error(
            "CVPixelBufferLockBaseAddress",
            ret,
        ));
    }
    let frame = unsafe { pixbuf::pixel_buffer_to_frame(vt, buffer) };
    unsafe { (vt.cv_pb_unlock)(buffer, K_CV_PIXEL_BUFFER_LOCK_FLAGS_READ_ONLY) };
    // A picture in a layout the bridge cannot hand on: this decoder
    // cannot serve the stream.
    frame.map_err(Error::unsupported)
}

/// A decoded picture as the output callback files it.
pub(crate) enum Arrived {
    /// Copied out of the buffer in the callback (the default).
    Memory(VideoFrame),
    /// The buffer itself, retained (the consumer asked for surfaces).
    Buffer(Retained),
}

/// The callback's part: take the picture in `buffer` either as a copy
/// or — `keep` — as a retained reference, with the label VideoToolbox
/// delivered it in and the buffer's `(width, height)`. Both ways refuse
/// the same buffers (a pixel format this crate does not read, an empty
/// picture), so asking for surfaces never changes which streams decode.
///
/// # Safety
/// `buffer` must be a valid, non-null `CVPixelBufferRef`.
pub(crate) unsafe fn take(
    vt: &sys::Vtable,
    buffer: sys::CVPixelBufferRef,
    keep: bool,
) -> Result<(Arrived, PixelFormat, (u32, u32))> {
    if !keep {
        let (frame, label, dims) = unsafe { copy_out(vt, buffer) }?;
        return Ok((Arrived::Memory(frame), label, dims));
    }
    let width = unsafe { (vt.cv_pb_get_width)(buffer) };
    let height = unsafe { (vt.cv_pb_get_height)(buffer) };
    let fourcc = unsafe { (vt.cv_pb_get_pixel_format)(buffer) };
    let label = pixbuf::label_for_fourcc(fourcc).ok_or_else(|| {
        Error::unsupported(format!(
            "unsupported CVPixelBuffer format '{}' (0x{fourcc:08x}, {width}x{height})",
            pixbuf::fourcc_str(fourcc)
        ))
    })?;
    if width == 0 || height == 0 {
        return Err(Error::unsupported(format!(
            "CVPixelBuffer with empty geometry {width}x{height}"
        )));
    }
    let retained = unsafe { Retained::retain(vt, buffer) };
    Ok((
        Arrived::Buffer(retained),
        label,
        (width as u32, height as u32),
    ))
}

/// A picture on its way out of a decoder, in display order.
pub(crate) enum Picture {
    Memory(VideoFrame),
    Surface(SurfaceFrame),
}

impl Picture {
    /// Bring an arrived picture to the negotiated `target` label (see
    /// [`pixbuf::deliver_as`]): a copy is converted now, a buffer is
    /// wrapped so that its read-back converts the same way. `None` when
    /// no conversion from `native` to `target` exists.
    pub(crate) fn deliver(
        arrived: Arrived,
        native: PixelFormat,
        target: PixelFormat,
        color: ColorSignal,
    ) -> Option<Self> {
        match arrived {
            Arrived::Memory(f) => pixbuf::deliver_as(f, native, target).map(Self::Memory),
            Arrived::Buffer(buffer) => pixbuf::can_deliver_as(native, target).then(|| {
                Self::Surface(SurfaceFrame::new(PixelBufferSurface {
                    buffer,
                    native,
                    target,
                    color,
                }))
            }),
        }
    }

    pub(crate) fn pts(&self) -> Option<i64> {
        match self {
            Self::Memory(f) => f.pts,
            Self::Surface(s) => s.pts,
        }
    }

    pub(crate) fn set_pts(&mut self, pts: Option<i64>) {
        match self {
            Self::Memory(f) => f.pts = pts,
            Self::Surface(s) => s.pts = pts,
        }
    }

    pub(crate) fn into_frame(self) -> Frame {
        match self {
            Self::Memory(f) => Frame::Video(f),
            Self::Surface(s) => Frame::Surface(s),
        }
    }
}

/// Geometry of one plane of a `CVPixelBuffer`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct PlaneLayout {
    /// Width of the plane in pixels (`CVPixelBufferGetWidthOfPlane`).
    /// For an interleaved chroma plane this counts chroma *pairs*.
    pub width: usize,
    /// Height of the plane in rows (`CVPixelBufferGetHeightOfPlane`).
    pub height: usize,
    /// Bytes from one row to the next
    /// (`CVPixelBufferGetBytesPerRowOfPlane`), padding included.
    pub bytes_per_row: usize,
}

/// The buffer behind a [`CV_PIXEL_BUFFER_SURFACE`] frame: one retained
/// `CVPixelBufferRef` and what the decoder knows about it. Reach it
/// from a frame with [`PixelBufferSurface::from_frame`]; see the
/// [module docs](self) for the rules.
pub struct PixelBufferSurface {
    buffer: Retained,
    /// Label the buffer's pixel format converts to.
    native: PixelFormat,
    /// Label of the stream (what `read_back` delivers).
    target: PixelFormat,
    color: ColorSignal,
}

impl PixelBufferSurface {
    /// The surface behind `frame`, when it is one of this crate's.
    pub fn from_frame(frame: &SurfaceFrame) -> Option<&Self> {
        frame.downcast_ref::<Self>()
    }

    /// The `CVPixelBufferRef`, borrowed: valid for as long as this
    /// surface lives. `CFRetain` it to keep it longer.
    pub fn as_ptr(&self) -> *mut c_void {
        self.buffer.0
    }

    /// The `IOSurfaceRef` backing the buffer (not retained), or null
    /// when the buffer has none or the system cannot tell. Hardware
    /// decoders deliver IOSurface-backed buffers; that surface is what a
    /// Metal texture is created from.
    pub fn io_surface(&self) -> *mut c_void {
        match sys::vtable().ok().and_then(|vt| vt.cv_pb_get_io_surface) {
            // SAFETY: a valid CVPixelBufferRef for the life of `self`.
            Some(get) => unsafe { get(self.buffer.0) },
            None => std::ptr::null_mut(),
        }
    }

    /// The buffer's `kCVPixelFormatType_*` four-character code (for
    /// example `'420v'` = `0x3432_3076`, `'x420'` for 10-bit 4:2:0) —
    /// the layout a renderer binds, as opposed to
    /// [`pixel_format`](Self::pixel_format), the layout of the
    /// read-back.
    pub fn pixel_format_type(&self) -> u32 {
        self.query(|vt, b| unsafe { (vt.cv_pb_get_pixel_format)(b) })
            .unwrap_or(0)
    }

    /// Picture width in pixels.
    pub fn width(&self) -> usize {
        self.query(|vt, b| unsafe { (vt.cv_pb_get_width)(b) })
            .unwrap_or(0)
    }

    /// Picture height in pixels.
    pub fn height(&self) -> usize {
        self.query(|vt, b| unsafe { (vt.cv_pb_get_height)(b) })
            .unwrap_or(0)
    }

    /// Number of planes of the buffer (`0` for a packed, non-planar
    /// pixel format — its single plane is then described by
    /// [`plane`](Self::plane)`(0)`).
    pub fn plane_count(&self) -> usize {
        self.query(|vt, b| unsafe { (vt.cv_pb_get_plane_count)(b) })
            .unwrap_or(0)
    }

    /// Geometry of plane `index`; `None` past the last plane. A packed
    /// (non-planar) buffer answers for index 0 with the whole picture.
    pub fn plane(&self, index: usize) -> Option<PlaneLayout> {
        self.query(|vt, b| unsafe {
            let planes = (vt.cv_pb_get_plane_count)(b);
            if planes == 0 {
                return (index == 0).then(|| PlaneLayout {
                    width: (vt.cv_pb_get_width)(b),
                    height: (vt.cv_pb_get_height)(b),
                    bytes_per_row: (vt.cv_pb_get_bpr)(b),
                });
            }
            (index < planes).then(|| PlaneLayout {
                width: (vt.cv_pb_get_width_of_plane)(b, index),
                height: (vt.cv_pb_get_height_of_plane)(b, index),
                bytes_per_row: (vt.cv_pb_get_bpr_of_plane)(b, index),
            })
        })
        .flatten()
    }

    /// The [`PixelFormat`] of the read-back — the stream's label, the
    /// one [`Decoder::output_params`](oxideav_core::Decoder::output_params)
    /// states.
    pub fn pixel_format(&self) -> PixelFormat {
        self.target
    }

    /// The stream's colour signal (range, primaries, transfer, matrix)
    /// as the decoder read it from the bitstream; unspecified parts are
    /// for the container's description to fill in.
    pub fn color_signal(&self) -> ColorSignal {
        self.color
    }

    fn query<T>(&self, ask: impl FnOnce(&sys::Vtable, sys::CVPixelBufferRef) -> T) -> Option<T> {
        sys::vtable().ok().map(|vt| ask(vt, self.buffer.0))
    }
}

impl SurfaceBuffer for PixelBufferSurface {
    fn kind(&self) -> SurfaceKind {
        CV_PIXEL_BUFFER_SURFACE
    }

    fn raw_handle(&self) -> *mut c_void {
        self.buffer.0
    }

    fn read_back(&self) -> Result<VideoFrame> {
        let vt = sys::vtable().map_err(|e| Error::unsupported(format!("videotoolbox: {e}")))?;
        // SAFETY: a valid CVPixelBufferRef for the life of `self`.
        let (frame, native, _) = unsafe { copy_out(vt, self.buffer.0) }?;
        pixbuf::deliver_as(frame, native, self.target).ok_or_else(|| {
            Error::unsupported(format!(
                "VideoToolbox delivered {native:?} frames but the stream is labelled {:?}",
                self.target
            ))
        })
    }

    /// Bytes of the buffer's planes (rows × bytes per row, padding
    /// included).
    fn pinned_bytes(&self) -> usize {
        let planes = self.plane_count().max(1);
        (0..planes)
            .filter_map(|i| self.plane(i))
            .map(|p| p.height * p.bytes_per_row)
            .sum()
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl std::fmt::Debug for PixelBufferSurface {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PixelBufferSurface")
            .field("buffer", &self.buffer.0)
            .field(
                "pixel_format_type",
                &pixbuf::fourcc_str(self.pixel_format_type()),
            )
            .field("native", &self.native)
            .field("pixel_format", &self.target)
            .finish()
    }
}
