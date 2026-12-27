//! Runtime-loaded VideoToolbox + supporting framework handles.
//!
//! Loaded once via `OnceLock` on first use and cached for the process
//! lifetime. If any framework fails to dlopen the cache stores the
//! error so subsequent calls don't repeatedly hammer dyld.
//!
//! Frameworks needed for a usable VT bridge:
//!
//! | Framework        | Purpose                                          |
//! |------------------|--------------------------------------------------|
//! | VideoToolbox     | `VTDecompressionSession*`, `VTCompressionSession*` |
//! | CoreVideo        | `CVPixelBuffer*`, `CVImageBuffer*`               |
//! | CoreMedia        | `CMSampleBuffer*`, `CMVideoFormatDescription*`   |
//! | CoreFoundation   | `CFRetain` / `CFRelease` / `CFNumber*` / `CFDictionary*` |

use dlsym::Library;
use std::ffi::c_void;
use std::sync::{Mutex, OnceLock};

// ─────────────────────────── opaque CF/CM/CV/VT types ─────────────────────────

/// Opaque types — pointer-sized; we only pass them around as raw `*mut`.
pub type CFTypeRef = *mut c_void;
pub type CFDictionaryRef = *mut c_void;
pub type CFAllocatorRef = *mut c_void;
pub type CFStringRef = *mut c_void;
pub type CFNumberRef = *mut c_void;
pub type CFArrayRef = *mut c_void;
pub type CFDataRef = *mut c_void;

pub type CMFormatDescriptionRef = *mut c_void;
pub type CMVideoFormatDescriptionRef = CMFormatDescriptionRef;
pub type CMSampleBufferRef = *mut c_void;
pub type CMBlockBufferRef = *mut c_void;

pub type CVPixelBufferRef = *mut c_void;
pub type CVImageBufferRef = *mut c_void;

pub type VTDecompressionSessionRef = *mut c_void;
pub type VTCompressionSessionRef = *mut c_void;

/// OSStatus (returned by most CM/VT functions).
pub type OSStatus = i32;
/// CVReturn (returned by CV functions).
pub type CVReturn = i32;

pub const K_OS_STATUS_NO_ERROR: OSStatus = 0;
pub const K_CV_RETURN_SUCCESS: CVReturn = 0;

/// CMTime: numerator/denominator/flags/epoch (64+32+32+64 = 24 bytes).
#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct CMTime {
    pub value: i64,
    pub timescale: i32,
    pub flags: u32,
    pub epoch: i64,
}

/// `kCMTimeFlags_Valid` (1 << 0) per CoreMedia's `CMTime.h`: "Must be
/// set, or the CMTime is considered invalid." All other flag bits
/// (rounded / ±infinity / indefinite) qualify a *valid* time; a CMTime
/// whose flags word has bit 0 clear is invalid regardless of its
/// value/timescale fields.
pub const K_CM_TIME_FLAGS_VALID: u32 = 1 << 0;
/// `kCMTimeFlags_HasBeenRounded`.
pub const K_CM_TIME_FLAGS_ROUNDED: u32 = 1 << 1;

impl CMTime {
    pub fn make(value: i64, timescale: i32) -> Self {
        Self {
            value,
            timescale,
            flags: K_CM_TIME_FLAGS_VALID,
            epoch: 0,
        }
    }

    pub fn zero() -> Self {
        Self::make(0, 1)
    }

    /// `kCMTimeInvalid` — the all-zero struct. Per `CMTime.h` a CMTime
    /// is invalid exactly when `kCMTimeFlags_Valid` is clear, and the
    /// exported `kCMTimeInvalid` constant is the zero-initialised
    /// struct. Use this (never a "valid" sentinel value such as
    /// `i64::MIN`) wherever the framework accepts an optional time,
    /// e.g. an unknown decode timestamp in `CMSampleTimingInfo`.
    pub fn invalid() -> Self {
        Self {
            value: 0,
            timescale: 0,
            flags: 0,
            epoch: 0,
        }
    }

    /// Whether the framework will treat this time as valid
    /// (`kCMTimeFlags_Valid` set).
    pub fn is_valid(&self) -> bool {
        self.flags & K_CM_TIME_FLAGS_VALID != 0
    }

    /// The time in ticks of `1 / timescale` s, `None` when it is not a
    /// number (invalid, indefinite) or does not fit.
    pub fn ticks(&self, timescale: i32) -> Option<i64> {
        if self.flags & !K_CM_TIME_FLAGS_ROUNDED != K_CM_TIME_FLAGS_VALID || self.timescale <= 0 {
            return None;
        }
        let ticks = i128::from(self.value) * i128::from(timescale) / i128::from(self.timescale);
        ticks.try_into().ok()
    }
}

/// CMSampleTimingInfo — used in CMSampleBufferCreateReady.
#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct CMSampleTimingInfo {
    pub duration: CMTime,
    pub presentation_time_stamp: CMTime,
    pub decode_time_stamp: CMTime,
}

impl CMSampleTimingInfo {
    pub fn zero() -> Self {
        Self {
            duration: CMTime::make(0, 1),
            presentation_time_stamp: CMTime::make(0, 1),
            decode_time_stamp: CMTime::invalid(),
        }
    }
}

// ─────────────────────────── VT callback types ────────────────────────────────

/// Callback for VTDecompressionSession: called by VT with each decoded frame.
/// `output_callback_ref_con` is our Box<dyn FnMut(...)> as *mut c_void.
/// `source_frame_ref_con` is unused (we use `output_callback_ref_con`).
///
/// The signature mirrors `VTDecompressionOutputCallback` from
/// `VideoToolbox/VTDecompressionSession.h` exactly — including the two
/// trailing by-value `CMTime` parameters (`presentationTimeStamp`,
/// `presentationDuration`). An earlier revision of this binding omitted
/// them; that happened to work on the AArch64 / x86-64 C calling
/// conventions (a callee may ignore trailing arguments), but it made the
/// decoded frame's presentation timestamp unrecoverable, so every
/// decoded `VideoFrame` came back with `pts: None`.
pub type VTDecompressionOutputCallback = unsafe extern "C" fn(
    decomp_output_ref_con: *mut c_void,
    source_frame_ref_con: *mut c_void,
    status: OSStatus,
    info_flags: u32,
    image_buffer: CVImageBufferRef,
    presentation_time_stamp: CMTime,
    presentation_duration: CMTime,
);

/// Wrapper passed to VT as the record.
#[repr(C)]
pub struct VTDecompressionOutputCallbackRecord {
    pub decomp_output_callback: VTDecompressionOutputCallback,
    pub decomp_output_ref_con: *mut c_void,
}

/// Callback for VTCompressionSession: called by VT with each encoded sample buffer.
pub type VTCompressionOutputCallback = unsafe extern "C" fn(
    output_callback_ref_con: *mut c_void,
    source_frame_ref_con: *mut c_void,
    status: OSStatus,
    info_flags: u32,
    sample_buffer: CMSampleBufferRef,
);

// ─────────────────────────── CFStringEncoding ─────────────────────────────────

pub const K_CF_STRING_ENCODING_UTF8: u32 = 0x08000100;

// ─────────────────────────── CFNumberType ─────────────────────────────────────

pub const K_CF_NUMBER_SI_NT32_TYPE: i32 = 3;
pub const K_CF_NUMBER_SI_NT64_TYPE: i32 = 4;
/// `kCFNumberFloat32Type` per Apple's `CFNumber.h` enum order
/// (kCFNumberSInt8Type = 1 .. kCFNumberFloat32Type = 5,
/// kCFNumberFloat64Type = 6). Used to wrap the
/// `kVTCompressionPropertyKey_Quality` value (CFNumber 0.0..1.0).
pub const K_CF_NUMBER_FLOAT_32_TYPE: i32 = 5;
/// `kCFNumberFloat64Type` per Apple's `CFNumber.h` enum order
/// (immediately follows `kCFNumberFloat32Type`). Used to wrap the
/// `kVTCompressionPropertyKey_MaxKeyFrameIntervalDuration` value
/// (CFNumber\<seconds\>) and the `kVTCompressionPropertyKey_ExpectedFrameRate`
/// value (CFNumber, fps), both documented in
/// `VideoToolbox/VTCompressionProperties.h`.
pub const K_CF_NUMBER_FLOAT_64_TYPE: i32 = 6;

// ─────────────────────────── kCVPixelFormatType constants ─────────────────────

/// '420v' — video-range 4:2:0, biplanar Y+UV (NV12 variant used by VT).
#[allow(non_upper_case_globals)]
pub const K_CV_PIXEL_FORMAT_420_YPCBCRi8_BI_PLANAR_VIDEO_RANGE: u32 = 0x34323076; // '420v'
/// '420f' — full-range 4:2:0, biplanar Y+UV.
#[allow(non_upper_case_globals)]
pub const K_CV_PIXEL_FORMAT_420_YPCBCRi8_BI_PLANAR_FULL_RANGE: u32 = 0x34323066; // '420f'

// kCVPixelBufferLockFlags_ReadOnly = 1
/// Pass the same flags to `CVPixelBufferLockBaseAddress` and to the
/// matching `CVPixelBufferUnlockBaseAddress`.
pub const K_CV_PIXEL_BUFFER_LOCK_FLAGS_READ_ONLY: u64 = 1;

/// `VTDecodeFrameFlags` (platform SDK `VideoToolbox/VTErrors.h`):
/// `kVTDecodeFrame_EnableAsynchronousDecompression`.
pub const K_VT_DECODE_FRAME_ENABLE_ASYNCHRONOUS_DECOMPRESSION: u32 = 1 << 0;
/// `kVTDecodeFrame_DoNotOutputFrame`.
pub const K_VT_DECODE_FRAME_DO_NOT_OUTPUT_FRAME: u32 = 1 << 1;
/// `kVTDecodeFrame_EnableTemporalProcessing` — the decoder may hold
/// frames and emit them in display order.
pub const K_VT_DECODE_FRAME_ENABLE_TEMPORAL_PROCESSING: u32 = 1 << 3;
/// `VTDecodeInfoFlags`: `kVTDecodeInfo_FrameDropped`.
pub const K_VT_DECODE_INFO_FRAME_DROPPED: u32 = 1 << 1;

// ─────────────────────────── Function pointer types ───────────────────────────

// VideoToolbox
pub type FnVTDecompressionSessionCreate = unsafe extern "C" fn(
    allocator: CFAllocatorRef,
    video_format_description: CMVideoFormatDescriptionRef,
    video_decoder_specification: CFDictionaryRef,
    destination_image_buffer_attributes: CFDictionaryRef,
    output_callback: *const VTDecompressionOutputCallbackRecord,
    decomp_session_out: *mut VTDecompressionSessionRef,
) -> OSStatus;

/// `VTDecompressionSessionCanAcceptFormatDescription` → `Boolean`.
pub type FnVTDecompressionSessionCanAcceptFormatDescription = unsafe extern "C" fn(
    session: VTDecompressionSessionRef,
    new_format_desc: CMFormatDescriptionRef,
) -> u8;

pub type FnVTDecompressionSessionDecodeFrame = unsafe extern "C" fn(
    session: VTDecompressionSessionRef,
    sample_buffer: CMSampleBufferRef,
    decode_flags: u32,
    source_frame_ref_con: *mut c_void,
    info_flags_out: *mut u32,
) -> OSStatus;

pub type FnVTDecompressionSessionFinishDelayedFrames =
    unsafe extern "C" fn(session: VTDecompressionSessionRef) -> OSStatus;

pub type FnVTDecompressionSessionInvalidate =
    unsafe extern "C" fn(session: VTDecompressionSessionRef);

pub type FnVTCompressionSessionCreate = unsafe extern "C" fn(
    allocator: CFAllocatorRef,
    width: i32,
    height: i32,
    codec_type: u32,
    encoder_specification: CFDictionaryRef,
    source_image_buffer_attributes: CFDictionaryRef,
    compressed_data_allocator: CFAllocatorRef,
    output_callback: VTCompressionOutputCallback,
    output_callback_ref_con: *mut c_void,
    compression_session_out: *mut VTCompressionSessionRef,
) -> OSStatus;

pub type FnVTCompressionSessionEncodeFrame = unsafe extern "C" fn(
    session: VTCompressionSessionRef,
    image_buffer: CVImageBufferRef,
    presentation_time_stamp: CMTime,
    duration: CMTime,
    frame_properties: CFDictionaryRef,
    source_frame_ref_con: *mut c_void,
    info_flags_out: *mut u32,
) -> OSStatus;

pub type FnVTCompressionSessionCompleteFrames = unsafe extern "C" fn(
    session: VTCompressionSessionRef,
    complete_until_presentation_time_stamp: CMTime,
) -> OSStatus;

pub type FnVTCompressionSessionInvalidate = unsafe extern "C" fn(session: VTCompressionSessionRef);

pub type FnVTCompressionSessionPrepareToEncodeFrames =
    unsafe extern "C" fn(session: VTCompressionSessionRef) -> OSStatus;

/// `VTRegisterSupplementalVideoDecoderIfAvailable(codecType)` — declared in
/// `VideoToolbox/VTUtilities.h` as
/// `void VTRegisterSupplementalVideoDecoderIfAvailable( CMVideoCodecType codecType )`,
/// `API_AVAILABLE(macos(11.0), ios(26.2), tvos(26.2), visionos(26.2))`.
/// `CMVideoCodecType` is a `FourCharCode` (`u32`). Resolved optionally —
/// see [`Vtable::vt_register_supplemental_decoder`].
pub type FnVTRegisterSupplementalVideoDecoderIfAvailable = unsafe extern "C" fn(codec_type: u32);

/// `VTIsHardwareDecodeSupported(codecType)` — declared in
/// `VideoToolbox/VTDecompressionSession.h` as
/// `Boolean VTIsHardwareDecodeSupported( CMVideoCodecType codecType )`,
/// `API_AVAILABLE(macos(10.13), ios(11.0), tvos(11.0), visionos(1.0))`.
/// `Boolean` is `unsigned char`. Resolved optionally.
pub type FnVTIsHardwareDecodeSupported = unsafe extern "C" fn(codec_type: u32) -> u8;

pub type FnVTSessionSetProperty = unsafe extern "C" fn(
    session: *mut c_void,
    property_key: CFStringRef,
    property_value: CFTypeRef,
) -> OSStatus;

// CoreMedia
pub type FnCMSampleBufferCreateReady = unsafe extern "C" fn(
    allocator: CFAllocatorRef,
    data_buffer: CMBlockBufferRef,
    format_description: CMFormatDescriptionRef,
    num_samples: i64,
    num_sample_timing_entries: i64,
    sample_timing_array: *const CMSampleTimingInfo,
    num_sample_size_entries: i64,
    sample_size_array: *const usize,
    sample_buffer_out: *mut CMSampleBufferRef,
) -> OSStatus;

pub type FnCMSampleBufferGetDataBuffer =
    unsafe extern "C" fn(sample_buffer: CMSampleBufferRef) -> CMBlockBufferRef;

/// `CMSampleBufferGetPresentationTimeStamp` /
/// `CMSampleBufferGetDecodeTimeStamp`.
pub type FnCMSampleBufferGetTimeStamp =
    unsafe extern "C" fn(sample_buffer: CMSampleBufferRef) -> CMTime;

pub type FnCMBlockBufferCopyDataBytes = unsafe extern "C" fn(
    the_source_buffer: CMBlockBufferRef,
    offset_to_data: usize,
    data_length: usize,
    destination: *mut c_void,
) -> OSStatus;

pub type FnCMSampleBufferGetImageBuffer =
    unsafe extern "C" fn(sample_buffer: CMSampleBufferRef) -> CVImageBufferRef;

pub type FnCMBlockBufferCreateWithMemoryBlock = unsafe extern "C" fn(
    structure_allocator: CFAllocatorRef,
    memory_block: *mut c_void,
    block_length: usize,
    block_allocator: CFAllocatorRef,
    custom_block_source: *const c_void,
    offset_to_data: usize,
    data_length: usize,
    flags: u32,
    block_buffer_out: *mut CMBlockBufferRef,
) -> OSStatus;

pub type FnCMBlockBufferGetDataLength = unsafe extern "C" fn(the_buffer: CMBlockBufferRef) -> usize;

pub type FnCMVideoFormatDescriptionCreate = unsafe extern "C" fn(
    allocator: CFAllocatorRef,
    codec_type: u32,
    width: i32,
    height: i32,
    extensions: CFDictionaryRef,
    format_description_out: *mut CMVideoFormatDescriptionRef,
) -> OSStatus;

pub type FnCMVideoFormatDescriptionCreateFromH264ParameterSets = unsafe extern "C" fn(
    allocator: CFAllocatorRef,
    parameter_set_count: usize,
    parameter_set_pointers: *const *const u8,
    parameter_set_sizes: *const usize,
    nal_unit_header_length: i32,
    format_description_out: *mut CMVideoFormatDescriptionRef,
) -> OSStatus;

pub type FnCMVideoFormatDescriptionCreateFromHEVCParameterSets = unsafe extern "C" fn(
    allocator: CFAllocatorRef,
    parameter_set_count: usize,
    parameter_set_pointers: *const *const u8,
    parameter_set_sizes: *const usize,
    nal_unit_header_length: i32,
    extensions: CFDictionaryRef,
    format_description_out: *mut CMVideoFormatDescriptionRef,
) -> OSStatus;

pub type FnCMVideoFormatDescriptionGetH264ParameterSetAtIndex = unsafe extern "C" fn(
    video_desc: CMVideoFormatDescriptionRef,
    parameter_set_index: usize,
    parameter_set_pointer_out: *mut *const u8,
    parameter_set_size_out: *mut usize,
    parameter_set_count_out: *mut usize,
    nal_unit_header_length_out: *mut i32,
) -> OSStatus;

pub type FnCMVideoFormatDescriptionGetHEVCParameterSetAtIndex = unsafe extern "C" fn(
    video_desc: CMVideoFormatDescriptionRef,
    parameter_set_index: usize,
    parameter_set_pointer_out: *mut *const u8,
    parameter_set_size_out: *mut usize,
    parameter_set_count_out: *mut usize,
    nal_unit_header_length_out: *mut i32,
) -> OSStatus;

pub type FnCMSampleBufferGetFormatDescription =
    unsafe extern "C" fn(sample_buffer: CMSampleBufferRef) -> CMFormatDescriptionRef;

// CoreVideo
pub type FnCVPixelBufferCreateWithBytes = unsafe extern "C" fn(
    allocator: CFAllocatorRef,
    width: usize,
    height: usize,
    pixel_format_type: u32,
    base_address: *mut c_void,
    bytes_per_row: usize,
    release_callback: Option<unsafe extern "C" fn(*mut c_void, *const c_void)>,
    release_ref_con: *mut c_void,
    pixel_buffer_attributes: CFDictionaryRef,
    pixel_buffer_out: *mut CVPixelBufferRef,
) -> CVReturn;

/// `CVPixelBufferReleasePlanarBytesCallback` per CoreVideo's
/// `CVPixelBuffer.h`: **five** parameters —
/// `(releaseRefCon, dataPtr, dataSize, numberOfPlanes, planeAddresses[])`.
/// (The two-parameter shape belongs to the non-planar
/// `CVPixelBufferReleaseBytesCallback` used by
/// `CVPixelBufferCreateWithBytes`; an earlier revision of this binding
/// used that arity for the planar variant, which the C calling
/// convention tolerated but which hid the plane-address array.)
pub type CVPixelBufferReleasePlanarBytesCallback = unsafe extern "C" fn(
    release_ref_con: *mut c_void,
    data_ptr: *const c_void,
    data_size: usize,
    number_of_planes: usize,
    plane_addresses: *const *const c_void,
);

pub type FnCVPixelBufferCreateWithPlanarBytes = unsafe extern "C" fn(
    allocator: CFAllocatorRef,
    width: usize,
    height: usize,
    pixel_format_type: u32,
    data_ptr: *mut c_void,
    data_size: usize,
    number_of_planes: usize,
    plane_base_address: *mut *mut c_void,
    plane_width: *const usize,
    plane_height: *const usize,
    plane_bytes_per_row: *const usize,
    release_callback: Option<CVPixelBufferReleasePlanarBytesCallback>,
    release_ref_con: *mut c_void,
    pixel_buffer_attributes: CFDictionaryRef,
    pixel_buffer_out: *mut CVPixelBufferRef,
) -> CVReturn;

pub type FnCVPixelBufferLockBaseAddress =
    unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef, lock_flags: u64) -> CVReturn;

pub type FnCVPixelBufferUnlockBaseAddress =
    unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef, unlock_flags: u64) -> CVReturn;

pub type FnCVPixelBufferGetBaseAddressOfPlane =
    unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef, plane_index: usize) -> *mut c_void;

pub type FnCVPixelBufferGetBytesPerRowOfPlane =
    unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef, plane_index: usize) -> usize;

pub type FnCVPixelBufferGetHeightOfPlane =
    unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef, plane_index: usize) -> usize;

pub type FnCVPixelBufferGetWidth = unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef) -> usize;

/// `CVPixelBufferGetWidthOfPlane` (`CoreVideo/CVPixelBuffer.h`).
pub type FnCVPixelBufferGetWidthOfPlane =
    unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef, plane_index: usize) -> usize;

/// `CVPixelBufferGetIOSurface` (`CoreVideo/CVPixelBufferIOSurface.h`):
/// the `IOSurfaceRef` backing the buffer, or null. Not retained.
pub type FnCVPixelBufferGetIOSurface =
    unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef) -> *mut c_void;

pub type FnCVPixelBufferGetHeight = unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef) -> usize;

pub type FnCVPixelBufferGetPixelFormatType =
    unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef) -> u32;

pub type FnCVPixelBufferGetPlaneCount =
    unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef) -> usize;

pub type FnCVPixelBufferIsPlanar = unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef) -> u8;

pub type FnCVPixelBufferGetBaseAddress =
    unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef) -> *mut c_void;

pub type FnCVPixelBufferGetBytesPerRow =
    unsafe extern "C" fn(pixel_buffer: CVPixelBufferRef) -> usize;

// CoreFoundation
pub type FnCFDictionaryCreate = unsafe extern "C" fn(
    allocator: CFAllocatorRef,
    keys: *const *const c_void,
    values: *const *const c_void,
    num_values: i64,
    key_callbacks: *const c_void,
    value_callbacks: *const c_void,
) -> CFDictionaryRef;

pub type FnCFNumberCreate = unsafe extern "C" fn(
    allocator: CFAllocatorRef,
    the_type: i32,
    value_ptr: *const c_void,
) -> CFNumberRef;

pub type FnCFStringCreateWithCString =
    unsafe extern "C" fn(alloc: CFAllocatorRef, c_str: *const u8, encoding: u32) -> CFStringRef;

/// `CFDataCreate(allocator, bytes, length)` — copies `bytes[0..length]`
/// into a fresh `CFData`. Used to wrap the ESDS / VOL configuration blob
/// for `kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms`.
pub type FnCFDataCreate =
    unsafe extern "C" fn(alloc: CFAllocatorRef, bytes: *const u8, length: i64) -> CFDataRef;

/// `CFArrayCreate(allocator, values, numValues, callBacks)` — copies the
/// `values` array of `numValues` `CFTypeRef` pointers into a fresh
/// `CFArray`. Used by the `kVTCompressionPropertyKey_DataRateLimits`
/// path, which takes `CFArray[CFNumber]` of alternating bytes-and-seconds
/// per Apple's `VTCompressionProperties.h`. The `callBacks` argument
/// must be `kCFTypeArrayCallBacks` (the exported `CFArrayCallBacks`
/// singleton for `CFType` elements); we resolve that as a data symbol
/// at vtable-load time.
pub type FnCFArrayCreate = unsafe extern "C" fn(
    alloc: CFAllocatorRef,
    values: *const *const c_void,
    num_values: i64,
    callbacks: *const c_void,
) -> CFArrayRef;

pub type FnCFRelease = unsafe extern "C" fn(cf: CFTypeRef);
pub type FnCFRetain = unsafe extern "C" fn(cf: CFTypeRef) -> CFTypeRef;

// ─────────────────────────── Framework struct ─────────────────────────────────

/// Handles to the four frameworks the VT bridge needs.
///
/// All four must load successfully — VideoToolbox depends transitively
/// on the other three, but `dlopen` doesn't pull them automatically
/// for us.
pub struct Framework {
    pub video_toolbox: Library,
    pub core_video: Library,
    pub core_media: Library,
    pub core_foundation: Library,
}

/// Resolved function pointers for all VT/CV/CM/CF operations.
///
/// Extracted once after framework load and cached. All fields are
/// `unsafe extern "C" fn(...)` pointer types — callers are responsible
/// for correct argument types and SAFETY invariants.
pub struct Vtable {
    // VT decode
    pub vt_decomp_create: FnVTDecompressionSessionCreate,
    pub vt_decomp_can_accept: FnVTDecompressionSessionCanAcceptFormatDescription,
    pub vt_decomp_decode: FnVTDecompressionSessionDecodeFrame,
    pub vt_decomp_finish: FnVTDecompressionSessionFinishDelayedFrames,
    /// `VTDecompressionSessionWaitForAsynchronousFrames` — the barrier
    /// that also finishes delayed (temporally re-ordered) frames.
    pub vt_decomp_wait: FnVTDecompressionSessionFinishDelayedFrames,
    pub vt_decomp_invalidate: FnVTDecompressionSessionInvalidate,
    // VT encode
    pub vt_comp_create: FnVTCompressionSessionCreate,
    pub vt_comp_encode: FnVTCompressionSessionEncodeFrame,
    pub vt_comp_complete: FnVTCompressionSessionCompleteFrames,
    pub vt_comp_invalidate: FnVTCompressionSessionInvalidate,
    pub vt_comp_prepare: FnVTCompressionSessionPrepareToEncodeFrames,
    pub vt_session_set_property: FnVTSessionSetProperty,
    /// `VTRegisterSupplementalVideoDecoderIfAvailable`, or `None` when the
    /// running system does not export it (macOS before 11.0, iOS-family
    /// systems before 26.2). Absence is not an error: no supplemental
    /// decoder is requested and session creation behaves as it always did.
    /// Call it through [`ensure_supplemental_decoder`], never directly.
    pub vt_register_supplemental_decoder: Option<FnVTRegisterSupplementalVideoDecoderIfAvailable>,
    /// `VTIsHardwareDecodeSupported`, or `None` when the running system
    /// does not export it (macOS before 10.13, iOS before 11.0). Call it
    /// through [`hardware_decode_supported`].
    pub vt_is_hw_decode_supported: Option<FnVTIsHardwareDecodeSupported>,
    // CM
    pub cm_sample_create_ready: FnCMSampleBufferCreateReady,
    pub cm_sample_get_data_buffer: FnCMSampleBufferGetDataBuffer,
    pub cm_sample_get_pts: FnCMSampleBufferGetTimeStamp,
    pub cm_sample_get_dts: FnCMSampleBufferGetTimeStamp,
    pub cm_block_copy_data: FnCMBlockBufferCopyDataBytes,
    pub cm_sample_get_image_buffer: FnCMSampleBufferGetImageBuffer,
    pub cm_block_create_with_mem: FnCMBlockBufferCreateWithMemoryBlock,
    pub cm_block_get_data_length: FnCMBlockBufferGetDataLength,
    pub cm_video_fmt_create: FnCMVideoFormatDescriptionCreate,
    pub cm_fmt_from_h264_params: FnCMVideoFormatDescriptionCreateFromH264ParameterSets,
    pub cm_fmt_from_hevc_params: FnCMVideoFormatDescriptionCreateFromHEVCParameterSets,
    pub cm_fmt_h264_param_at_idx: FnCMVideoFormatDescriptionGetH264ParameterSetAtIndex,
    pub cm_fmt_hevc_param_at_idx: FnCMVideoFormatDescriptionGetHEVCParameterSetAtIndex,
    pub cm_sample_get_format_desc: FnCMSampleBufferGetFormatDescription,
    // CV
    pub cv_pb_create_planar: FnCVPixelBufferCreateWithPlanarBytes,
    pub cv_pb_lock: FnCVPixelBufferLockBaseAddress,
    pub cv_pb_unlock: FnCVPixelBufferUnlockBaseAddress,
    pub cv_pb_get_base_of_plane: FnCVPixelBufferGetBaseAddressOfPlane,
    pub cv_pb_get_bpr_of_plane: FnCVPixelBufferGetBytesPerRowOfPlane,
    pub cv_pb_get_height_of_plane: FnCVPixelBufferGetHeightOfPlane,
    pub cv_pb_get_width: FnCVPixelBufferGetWidth,
    pub cv_pb_get_height: FnCVPixelBufferGetHeight,
    pub cv_pb_get_pixel_format: FnCVPixelBufferGetPixelFormatType,
    pub cv_pb_get_plane_count: FnCVPixelBufferGetPlaneCount,
    pub cv_pb_is_planar: FnCVPixelBufferIsPlanar,
    pub cv_pb_get_base: FnCVPixelBufferGetBaseAddress,
    pub cv_pb_get_bpr: FnCVPixelBufferGetBytesPerRow,
    pub cv_pb_get_width_of_plane: FnCVPixelBufferGetWidthOfPlane,
    /// `CVPixelBufferGetIOSurface`, where CoreVideo exports it.
    pub cv_pb_get_io_surface: Option<FnCVPixelBufferGetIOSurface>,
    /// `kCVPixelBufferMetalCompatibilityKey` (macOS 10.11+ / iOS 8+):
    /// the framework's own `CFStringRef` constant, `None` where
    /// CoreVideo does not export it. Never release this.
    pub cv_metal_compatibility_key: Option<CFTypeRef>,
    // CF
    pub cf_dict_create: FnCFDictionaryCreate,
    pub cf_number_create: FnCFNumberCreate,
    pub cf_string_create: FnCFStringCreateWithCString,
    pub cf_data_create: FnCFDataCreate,
    pub cf_array_create: FnCFArrayCreate,
    /// `kCFTypeArrayCallBacks` — Apple's exported `CFArrayCallBacks`
    /// singleton for `CFType`-pointer element arrays. Resolved as a data
    /// symbol from `CoreFoundation` and passed to `CFArrayCreate` so the
    /// freshly-created array retains and releases its `CFNumberRef`
    /// elements correctly. Used by the `DataRateLimits` write path.
    pub cf_type_array_callbacks: *const c_void,
    /// `kCFTypeDictionaryKeyCallBacks` / `kCFTypeDictionaryValueCallBacks`
    /// — the exported `CFDictionary{Key,Value}CallBacks` singletons for
    /// `CFType` keys/values. Passing these to `CFDictionaryCreate` makes
    /// the dictionary hash and compare keys with `CFEqual` (so a
    /// runtime-created `CFString` key matches the framework's own
    /// constant) and retain/release entries correctly. Used by the
    /// hardware-acceleration session-specification dictionaries.
    pub cf_type_dict_key_callbacks: *const c_void,
    pub cf_type_dict_value_callbacks: *const c_void,
    /// `kCFBooleanTrue` / `kCFBooleanFalse` — the process-lifetime
    /// `CFBoolean` singletons, loaded from the exported `CFBooleanRef`
    /// data symbols. Never release these.
    pub cf_boolean_true: CFTypeRef,
    pub cf_boolean_false: CFTypeRef,
    /// `kCVPixelBufferPixelFormatTypeKey` — CoreVideo's exported
    /// `CFStringRef` constant naming the pixel-format entry of a
    /// pixel-buffer attributes dictionary. Loaded as a data symbol so the
    /// `destinationImageBufferAttributes` dictionary carries the
    /// framework's own key (a `CFString` built from the symbol's *name*
    /// never matches, and the request is silently ignored). Never
    /// release this.
    pub cv_pixel_format_type_key: CFTypeRef,
    pub cf_release: FnCFRelease,
    pub cf_retain: FnCFRetain,
    // Keep libraries alive
    _vt: Library,
    _cv: Library,
    _cm: Library,
    _cf: Library,
}

// SAFETY: `cf_type_array_callbacks` is a stable read-only data symbol
// exported by CoreFoundation (`kCFTypeArrayCallBacks`), valid for the
// process lifetime; no thread-affinity. The function pointers in the
// vtable are already `extern "C" fn` and therefore Send + Sync.
unsafe impl Send for Vtable {}
unsafe impl Sync for Vtable {}

/// Process-wide cache. `OnceLock` so concurrent first calls collapse
/// to a single load. Stored as `Result` so the dlopen failure surface
/// is visible to callers without a re-load attempt.
static VTABLE: OnceLock<Result<Vtable, String>> = OnceLock::new();

/// Get (or load) the fully-resolved vtable. Returns the cached `Err` if a
/// previous load attempt failed.
pub fn vtable() -> Result<&'static Vtable, &'static str> {
    VTABLE
        .get_or_init(load_vtable)
        .as_ref()
        .map_err(|s| s.as_str())
}

/// Legacy `framework()` helper — kept for the smoke test in the `sys` module.
/// Returns a thin wrapper that just confirms the libraries load.
static FRAMEWORK: OnceLock<Result<FrameworkSmoke, String>> = OnceLock::new();

pub struct FrameworkSmoke {
    pub video_toolbox: Library,
    pub core_video: Library,
    pub core_media: Library,
    pub core_foundation: Library,
}

pub fn framework() -> Result<&'static FrameworkSmoke, &'static str> {
    FRAMEWORK
        .get_or_init(load_smoke)
        .as_ref()
        .map_err(|s| s.as_str())
}

fn load_smoke() -> Result<FrameworkSmoke, String> {
    Ok(FrameworkSmoke {
        video_toolbox: open("/System/Library/Frameworks/VideoToolbox.framework/VideoToolbox")?,
        core_video: open("/System/Library/Frameworks/CoreVideo.framework/CoreVideo")?,
        core_media: open("/System/Library/Frameworks/CoreMedia.framework/CoreMedia")?,
        core_foundation: open(
            "/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation",
        )?,
    })
}

fn load_vtable() -> Result<Vtable, String> {
    let vt = open("/System/Library/Frameworks/VideoToolbox.framework/VideoToolbox")?;
    let cv = open("/System/Library/Frameworks/CoreVideo.framework/CoreVideo")?;
    let cm = open("/System/Library/Frameworks/CoreMedia.framework/CoreMedia")?;
    let cf = open("/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation")?;

    // Resolve one symbol from `$lib` as `$ty` and detach it from the
    // library borrow. Detaching is sound because the `Vtable` stores the
    // four `Library` handles next to the pointers, so a pointer can never
    // outlive the mapping it was resolved from.
    macro_rules! sym {
        ($lib:expr, $name:expr, $ty:ty) => {{
            // SAFETY: `$ty` is the C signature (or data pointer type) of
            // `$name` as declared in the framework header; see above for
            // why the pointer may leave the `Symbol` borrow.
            unsafe {
                $lib.get::<$ty>($name)
                    .map_err(|e| format!("dlsym {}: {}", $name, e))?
                    .into_inner()
            }
        }};
    }

    // Entry points that newer systems export and older ones do not. A
    // missing symbol is the documented "not available here" answer, so it
    // must not fail the vtable load.
    //
    // SAFETY: each type is the header signature of the named symbol
    // (`VTUtilities.h`, `VTDecompressionSession.h`); `vt` moves into the
    // returned `Vtable` next to the pointers.
    let (vt_register_supplemental_decoder, vt_is_hw_decode_supported) = unsafe {
        (
            optional_symbol::<FnVTRegisterSupplementalVideoDecoderIfAvailable>(
                &vt,
                "VTRegisterSupplementalVideoDecoderIfAvailable",
            ),
            optional_symbol::<FnVTIsHardwareDecodeSupported>(&vt, "VTIsHardwareDecodeSupported"),
        )
    };

    Ok(Vtable {
        vt_decomp_create: sym!(
            vt,
            "VTDecompressionSessionCreate",
            FnVTDecompressionSessionCreate
        ),
        vt_decomp_can_accept: sym!(
            vt,
            "VTDecompressionSessionCanAcceptFormatDescription",
            FnVTDecompressionSessionCanAcceptFormatDescription
        ),
        vt_decomp_decode: sym!(
            vt,
            "VTDecompressionSessionDecodeFrame",
            FnVTDecompressionSessionDecodeFrame
        ),
        vt_decomp_finish: sym!(
            vt,
            "VTDecompressionSessionFinishDelayedFrames",
            FnVTDecompressionSessionFinishDelayedFrames
        ),
        vt_decomp_wait: sym!(
            vt,
            "VTDecompressionSessionWaitForAsynchronousFrames",
            FnVTDecompressionSessionFinishDelayedFrames
        ),
        vt_decomp_invalidate: sym!(
            vt,
            "VTDecompressionSessionInvalidate",
            FnVTDecompressionSessionInvalidate
        ),
        vt_comp_create: sym!(
            vt,
            "VTCompressionSessionCreate",
            FnVTCompressionSessionCreate
        ),
        vt_comp_encode: sym!(
            vt,
            "VTCompressionSessionEncodeFrame",
            FnVTCompressionSessionEncodeFrame
        ),
        vt_comp_complete: sym!(
            vt,
            "VTCompressionSessionCompleteFrames",
            FnVTCompressionSessionCompleteFrames
        ),
        vt_comp_invalidate: sym!(
            vt,
            "VTCompressionSessionInvalidate",
            FnVTCompressionSessionInvalidate
        ),
        vt_comp_prepare: sym!(
            vt,
            "VTCompressionSessionPrepareToEncodeFrames",
            FnVTCompressionSessionPrepareToEncodeFrames
        ),
        vt_session_set_property: sym!(vt, "VTSessionSetProperty", FnVTSessionSetProperty),
        vt_register_supplemental_decoder,
        vt_is_hw_decode_supported,
        cm_sample_create_ready: sym!(cm, "CMSampleBufferCreateReady", FnCMSampleBufferCreateReady),
        cm_sample_get_data_buffer: sym!(
            cm,
            "CMSampleBufferGetDataBuffer",
            FnCMSampleBufferGetDataBuffer
        ),
        cm_sample_get_pts: sym!(
            cm,
            "CMSampleBufferGetPresentationTimeStamp",
            FnCMSampleBufferGetTimeStamp
        ),
        cm_sample_get_dts: sym!(
            cm,
            "CMSampleBufferGetDecodeTimeStamp",
            FnCMSampleBufferGetTimeStamp
        ),
        cm_block_copy_data: sym!(
            cm,
            "CMBlockBufferCopyDataBytes",
            FnCMBlockBufferCopyDataBytes
        ),
        cm_sample_get_image_buffer: sym!(
            cm,
            "CMSampleBufferGetImageBuffer",
            FnCMSampleBufferGetImageBuffer
        ),
        cm_block_create_with_mem: sym!(
            cm,
            "CMBlockBufferCreateWithMemoryBlock",
            FnCMBlockBufferCreateWithMemoryBlock
        ),
        cm_block_get_data_length: sym!(
            cm,
            "CMBlockBufferGetDataLength",
            FnCMBlockBufferGetDataLength
        ),
        cm_video_fmt_create: sym!(
            cm,
            "CMVideoFormatDescriptionCreate",
            FnCMVideoFormatDescriptionCreate
        ),
        cm_fmt_from_h264_params: sym!(
            cm,
            "CMVideoFormatDescriptionCreateFromH264ParameterSets",
            FnCMVideoFormatDescriptionCreateFromH264ParameterSets
        ),
        cm_fmt_from_hevc_params: sym!(
            cm,
            "CMVideoFormatDescriptionCreateFromHEVCParameterSets",
            FnCMVideoFormatDescriptionCreateFromHEVCParameterSets
        ),
        cm_fmt_h264_param_at_idx: sym!(
            cm,
            "CMVideoFormatDescriptionGetH264ParameterSetAtIndex",
            FnCMVideoFormatDescriptionGetH264ParameterSetAtIndex
        ),
        cm_fmt_hevc_param_at_idx: sym!(
            cm,
            "CMVideoFormatDescriptionGetHEVCParameterSetAtIndex",
            FnCMVideoFormatDescriptionGetHEVCParameterSetAtIndex
        ),
        cm_sample_get_format_desc: sym!(
            cm,
            "CMSampleBufferGetFormatDescription",
            FnCMSampleBufferGetFormatDescription
        ),
        // `CVPixelBufferCreateWithPlanarBytes` takes 14 arguments — past the
        // 12-argument cap of dlsym's function-pointer `SymbolType` impls —
        // so it is resolved as a data address and re-typed here, with the
        // null check `Library::get` would otherwise perform for us.
        cv_pb_create_planar: {
            let addr = sym!(cv, "CVPixelBufferCreateWithPlanarBytes", *const c_void);
            if addr.is_null() {
                return Err("dlsym CVPixelBufferCreateWithPlanarBytes: null address".into());
            }
            // SAFETY: the address was resolved from CoreVideo under this
            // exact exported name and is non-null; `FnCVPixelBufferCreateWithPlanarBytes`
            // is its header signature. `cv` is kept alive in `_cv` below.
            unsafe {
                std::mem::transmute::<*const c_void, FnCVPixelBufferCreateWithPlanarBytes>(addr)
            }
        },
        cv_pb_lock: sym!(
            cv,
            "CVPixelBufferLockBaseAddress",
            FnCVPixelBufferLockBaseAddress
        ),
        cv_pb_unlock: sym!(
            cv,
            "CVPixelBufferUnlockBaseAddress",
            FnCVPixelBufferUnlockBaseAddress
        ),
        cv_pb_get_base_of_plane: sym!(
            cv,
            "CVPixelBufferGetBaseAddressOfPlane",
            FnCVPixelBufferGetBaseAddressOfPlane
        ),
        cv_pb_get_bpr_of_plane: sym!(
            cv,
            "CVPixelBufferGetBytesPerRowOfPlane",
            FnCVPixelBufferGetBytesPerRowOfPlane
        ),
        cv_pb_get_height_of_plane: sym!(
            cv,
            "CVPixelBufferGetHeightOfPlane",
            FnCVPixelBufferGetHeightOfPlane
        ),
        cv_pb_get_width: sym!(cv, "CVPixelBufferGetWidth", FnCVPixelBufferGetWidth),
        cv_pb_get_height: sym!(cv, "CVPixelBufferGetHeight", FnCVPixelBufferGetHeight),
        cv_pb_get_pixel_format: sym!(
            cv,
            "CVPixelBufferGetPixelFormatType",
            FnCVPixelBufferGetPixelFormatType
        ),
        cv_pb_get_plane_count: sym!(
            cv,
            "CVPixelBufferGetPlaneCount",
            FnCVPixelBufferGetPlaneCount
        ),
        cv_pb_is_planar: sym!(cv, "CVPixelBufferIsPlanar", FnCVPixelBufferIsPlanar),
        cv_pb_get_base: sym!(
            cv,
            "CVPixelBufferGetBaseAddress",
            FnCVPixelBufferGetBaseAddress
        ),
        cv_pb_get_bpr: sym!(
            cv,
            "CVPixelBufferGetBytesPerRow",
            FnCVPixelBufferGetBytesPerRow
        ),
        cf_dict_create: sym!(cf, "CFDictionaryCreate", FnCFDictionaryCreate),
        cf_number_create: sym!(cf, "CFNumberCreate", FnCFNumberCreate),
        cf_string_create: sym!(cf, "CFStringCreateWithCString", FnCFStringCreateWithCString),
        cf_data_create: sym!(cf, "CFDataCreate", FnCFDataCreate),
        cf_array_create: sym!(cf, "CFArrayCreate", FnCFArrayCreate),
        // `kCFTypeArrayCallBacks` is a *data* symbol (a static
        // `CFArrayCallBacks` struct), not a function. We resolve it as a
        // raw pointer and pass the *pointer* (not the value) to
        // `CFArrayCreate` so the freshly-created array retains/releases
        // its `CFType` elements correctly.
        // A data symbol resolved as `*const c_void` *is* the address the
        // linker stored — i.e. the address of the `CFArrayCallBacks` struct.
        cf_type_array_callbacks: sym!(cf, "kCFTypeArrayCallBacks", *const c_void),
        // Like `kCFTypeArrayCallBacks`, the dictionary callback symbols
        // *are* the callback structs — pass the symbol address itself.
        cf_type_dict_key_callbacks: sym!(cf, "kCFTypeDictionaryKeyCallBacks", *const c_void),
        cf_type_dict_value_callbacks: sym!(cf, "kCFTypeDictionaryValueCallBacks", *const c_void),
        // `kCFBooleanTrue` / `kCFBooleanFalse` are exported *variables*
        // of type `CFBooleanRef` — the symbol address is the location of
        // the pointer, so one extra load yields the singleton itself.
        //
        // SAFETY: the symbol is a process-lifetime `CFBooleanRef` variable
        // exported by CoreFoundation; reading it once through the resolved
        // address is a plain aligned load.
        cf_boolean_true: {
            let p = sym!(cf, "kCFBooleanTrue", *const CFTypeRef);
            unsafe { *p }
        },
        cf_boolean_false: {
            let p = sym!(cf, "kCFBooleanFalse", *const CFTypeRef);
            // SAFETY: as for `kCFBooleanTrue`.
            unsafe { *p }
        },
        cv_pb_get_width_of_plane: sym!(
            cv,
            "CVPixelBufferGetWidthOfPlane",
            FnCVPixelBufferGetWidthOfPlane
        ),
        // SAFETY: the header signature of the named symbol
        // (`CVPixelBufferIOSurface.h`); `cv` is kept alive in `_cv`.
        cv_pb_get_io_surface: unsafe {
            optional_symbol::<FnCVPixelBufferGetIOSurface>(&cv, "CVPixelBufferGetIOSurface")
        },
        cv_metal_compatibility_key: {
            // SAFETY: `kCVPixelBufferMetalCompatibilityKey` is CoreVideo's
            // exported `CFStringRef` constant variable (`CVPixelBuffer.h`);
            // when the symbol resolves it is a valid pointer to it.
            unsafe {
                optional_symbol::<*const CFTypeRef>(&cv, "kCVPixelBufferMetalCompatibilityKey")
                    .filter(|p| !p.is_null())
                    .map(|p| *p)
                    .filter(|key| !key.is_null())
            }
        },
        cv_pixel_format_type_key: {
            let p = sym!(cv, "kCVPixelBufferPixelFormatTypeKey", *const CFTypeRef);
            // SAFETY: `kCVPixelBufferPixelFormatTypeKey` is CoreVideo's
            // exported `CFStringRef` constant variable; same shape as the
            // booleans.
            unsafe { *p }
        },
        cf_release: sym!(cf, "CFRelease", FnCFRelease),
        cf_retain: sym!(cf, "CFRetain", FnCFRetain),
        _vt: vt,
        _cv: cv,
        _cm: cm,
        _cf: cf,
    })
}

/// Resolve `name` from `lib` as `T`, mapping every failure (symbol not
/// exported by this OS version, null address) to `None`.
///
/// # Safety
/// `T` must be the header-declared C signature of `name`, and `lib` must
/// stay loaded for as long as the returned pointer is used (the
/// [`Vtable`] stores both side by side).
unsafe fn optional_symbol<T: dlsym::SymbolType>(lib: &Library, name: &str) -> Option<T> {
    // SAFETY: forwarded to the caller, see above.
    unsafe { lib.get::<T>(name).ok().map(|s| s.into_inner()) }
}

// ─────────────────────── supplemental video decoders ──────────────────────────

/// `kCMVideoCodecType_VP9` (`'vp09'`), `CoreMedia/CMFormatDescription.h`.
pub const K_CM_VIDEO_CODEC_TYPE_VP9: u32 = 0x7670_3039;
/// `kCMVideoCodecType_AV1` (`'av01'`), `CoreMedia/CMFormatDescription.h`.
pub const K_CM_VIDEO_CODEC_TYPE_AV1: u32 = 0x6176_3031;

/// Codec types this crate asks VideoToolbox to register a supplemental
/// decoder for before it probes or creates a decoder for them.
///
/// `VTUtilities.h` documents the request as registering "a video decoder
/// for the provided CMVideoCodecType if such a decoder is present on the
/// system but not registered by default", and as a no-op otherwise, so
/// listing a type here is harmless on systems where its decoder is
/// already registered or does not exist.
pub const SUPPLEMENTAL_DECODER_CODEC_TYPES: [u32; 2] =
    [K_CM_VIDEO_CODEC_TYPE_VP9, K_CM_VIDEO_CODEC_TYPE_AV1];

/// What [`ensure_supplemental_decoder`] did for a codec type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SupplementalDecoder {
    /// The codec type is not one the crate requests a supplemental
    /// decoder for; nothing was called.
    NotApplicable,
    /// The framework or its registration entry point is missing on this
    /// system; nothing was called.
    Unavailable,
    /// The registration request has been made in this process (by this
    /// call or an earlier one). The request returns nothing, so this does
    /// not say a decoder exists — probe with [`hardware_decode_supported`]
    /// or create a session.
    Requested,
}

/// Once-per-codec-type gate around the registration request.
///
/// The lock is held across the framework call so a second thread asking
/// for the same codec type returns only after the request has completed.
struct SupplementalRequests {
    done: Mutex<Vec<u32>>,
}

impl SupplementalRequests {
    const fn new() -> Self {
        Self {
            done: Mutex::new(Vec::new()),
        }
    }

    fn ensure(
        &self,
        register: Option<FnVTRegisterSupplementalVideoDecoderIfAvailable>,
        codec_type: u32,
    ) -> SupplementalDecoder {
        if !SUPPLEMENTAL_DECODER_CODEC_TYPES.contains(&codec_type) {
            return SupplementalDecoder::NotApplicable;
        }
        let Some(register) = register else {
            return SupplementalDecoder::Unavailable;
        };
        let mut done = self.done.lock().unwrap_or_else(|e| e.into_inner());
        if !done.contains(&codec_type) {
            // SAFETY: `register` was resolved under the name
            // `VTRegisterSupplementalVideoDecoderIfAvailable` with its
            // header signature `void (CMVideoCodecType)`; it takes a plain
            // four-character code and has no other preconditions.
            unsafe { register(codec_type) };
            done.push(codec_type);
        }
        SupplementalDecoder::Requested
    }
}

static SUPPLEMENTAL_REQUESTS: SupplementalRequests = SupplementalRequests::new();

/// Ask VideoToolbox, once per process and codec type, to register its
/// supplemental decoder for `codec_type` when it has one.
///
/// Lazy by design: nothing happens at library load or at
/// `register()`; every decoder-session creation and every capability
/// probe for a type in [`SUPPLEMENTAL_DECODER_CODEC_TYPES`] passes through
/// here first. Never fails — on systems without the entry point the
/// result is [`SupplementalDecoder::Unavailable`] and the caller proceeds
/// exactly as before.
pub fn ensure_supplemental_decoder(codec_type: u32) -> SupplementalDecoder {
    if !SUPPLEMENTAL_DECODER_CODEC_TYPES.contains(&codec_type) {
        return SupplementalDecoder::NotApplicable;
    }
    let register = match vtable() {
        Ok(vt) => vt.vt_register_supplemental_decoder,
        Err(_) => None,
    };
    SUPPLEMENTAL_REQUESTS.ensure(register, codec_type)
}

/// Whether this system reports hardware decode support for `codec_type`
/// (`VTIsHardwareDecodeSupported`), asked after the supplemental-decoder
/// request for that type has been made.
///
/// `None` when the framework or the probe entry point is unavailable.
/// `Some(true)` "does not guarantee that hardware decode resources will
/// be available at all times" (`VTDecompressionSession.h`).
pub fn hardware_decode_supported(codec_type: u32) -> Option<bool> {
    let probe = vtable().ok()?.vt_is_hw_decode_supported?;
    ensure_supplemental_decoder(codec_type);
    // SAFETY: resolved under the name `VTIsHardwareDecodeSupported` with
    // its header signature `Boolean (CMVideoCodecType)`.
    Some(unsafe { probe(codec_type) } != 0)
}

#[cfg(target_os = "macos")]
fn open(path: &str) -> Result<Library, String> {
    // SAFETY: dlopen on a fixed system framework path with no init
    // callbacks; equivalent to a normal program startup load.
    unsafe { Library::open(path) }.map_err(|e| format!("dlopen {path}: {e}"))
}

#[cfg(target_os = "ios")]
fn open(_path: &str) -> Result<Library, String> {
    // On iOS the four system frameworks are link-loaded at process
    // start via build.rs `cargo:rustc-link-lib=framework=...`
    // directives. `dlsym::Library::this()` returns a handle equivalent
    // to `dlopen(NULL, ...)` — the host process's `RTLD_DEFAULT` —
    // and subsequent `Library::get::<T>("VT...")` calls resolve every
    // VT / CV / CM / CF symbol the vtable needs from the dyld shared
    // cache. The `_path` argument is unused on iOS (sandboxed apps
    // cannot reliably `dlopen` `/System/...` paths), but the four call
    // sites keep their string arguments for parity with the macOS branch.
    //
    // `dlsym::Library::this()` is safe to call — it maps the
    // already-loaded process image and is documented as the
    // `dlopen(NULL, ...)` equivalent. Resolving link-loaded framework
    // symbols from that handle is the iOS-conventional pattern. The
    // Library is materialised once on the first vtable load and
    // cached for the lifetime of the process.
    Library::this().map_err(|e| format!("dlopen(NULL) for {_path}: {e}"))
}

// ─────────────────────────── OSStatus taxonomy ────────────────────────────────

/// Statuses that mean "this codec / configuration is not available on
/// this host" rather than "the bridge misused the API" — the registry's
/// software-fallback path wants to treat these as `Unsupported`.
pub const K_VT_PROPERTY_NOT_SUPPORTED_ERR: OSStatus = -12900;
/// `codecBadDataErr`, the QuickTime-era status the MPEG-4 Part 2 decoder
/// answers with when it does not take the stream's headers.
pub const K_CODEC_BAD_DATA_ERR: OSStatus = -8969;
pub const K_VT_PARAMETER_ERR: OSStatus = -12902;
pub const K_VT_PIXEL_TRANSFER_NOT_SUPPORTED_ERR: OSStatus = -12905;
pub const K_VT_COULD_NOT_FIND_VIDEO_DECODER_ERR: OSStatus = -12906;
pub const K_VT_COULD_NOT_FIND_VIDEO_ENCODER_ERR: OSStatus = -12908;
pub const K_VT_VIDEO_DECODER_BAD_DATA_ERR: OSStatus = -12909;
pub const K_VT_VIDEO_DECODER_UNSUPPORTED_DATA_FORMAT_ERR: OSStatus = -12910;
pub const K_VT_VIDEO_DECODER_NOT_AVAILABLE_NOW_ERR: OSStatus = -12913;
pub const K_VT_VIDEO_ENCODER_NOT_AVAILABLE_NOW_ERR: OSStatus = -12915;
pub const K_VT_FORMAT_DESCRIPTION_CHANGE_NOT_SUPPORTED_ERR: OSStatus = -12916;
pub const K_VT_INVALID_SESSION_ERR: OSStatus = -12903;
pub const K_VT_ALLOCATION_FAILED_ERR: OSStatus = -12904;
pub const K_VT_COULD_NOT_CREATE_INSTANCE_ERR: OSStatus = -12907;
pub const K_VT_VIDEO_DECODER_MALFUNCTION_ERR: OSStatus = -12911;
pub const K_VT_VIDEO_DECODER_AUTHORIZATION_ERR: OSStatus = -12210;
pub const K_VT_VIDEO_DECODER_REMOVED_ERR: OSStatus = -17690;
pub const K_VT_SESSION_MALFUNCTION_ERR: OSStatus = -17691;
pub const K_VT_VIDEO_DECODER_REFERENCE_MISSING_ERR: OSStatus = -17694;
pub const K_VT_VIDEO_DECODER_CALLBACK_MESSAGING_ERR: OSStatus = -17695;
pub const K_VT_VIDEO_DECODER_UNKNOWN_ERR: OSStatus = -17696;
pub const K_VT_VIDEO_DECODER_NEEDS_ROSETTA_ERR: OSStatus = -17692;
pub const K_VT_VIDEO_ENCODER_NEEDS_ROSETTA_ERR: OSStatus = -17693;

// CoreMedia statuses a format description is refused with
// (`CMFormatDescription.h`, `CMFormatDescriptionBridge.h`) and the
// allocation failures of the buffer types the decoders build
// (`CMBlockBuffer.h`, `CMSampleBuffer.h`).
pub const K_CM_BLOCK_BUFFER_STRUCTURE_ALLOCATION_FAILED_ERR: OSStatus = -12700;
pub const K_CM_BLOCK_BUFFER_BLOCK_ALLOCATION_FAILED_ERR: OSStatus = -12701;
pub const K_CM_FORMAT_DESCRIPTION_ERROR_INVALID_PARAMETER: OSStatus = -12710;
pub const K_CM_FORMAT_DESCRIPTION_ERROR_ALLOCATION_FAILED: OSStatus = -12711;
pub const K_CM_FORMAT_DESCRIPTION_BRIDGE_ERROR_INVALID_PARAMETER: OSStatus = -12712;
pub const K_CM_FORMAT_DESCRIPTION_BRIDGE_ERROR_ALLOCATION_FAILED: OSStatus = -12713;
pub const K_CM_FORMAT_DESCRIPTION_BRIDGE_ERROR_INVALID_SERIALIZED_SAMPLE_DESCRIPTION: OSStatus =
    -12714;
pub const K_CM_FORMAT_DESCRIPTION_BRIDGE_ERROR_INVALID_FORMAT_DESCRIPTION: OSStatus = -12715;
pub const K_CM_FORMAT_DESCRIPTION_BRIDGE_ERROR_INCOMPATIBLE_FORMAT_DESCRIPTION: OSStatus = -12716;
pub const K_CM_FORMAT_DESCRIPTION_BRIDGE_ERROR_UNSUPPORTED_SAMPLE_DESCRIPTION_FLAVOR: OSStatus =
    -12717;
pub const K_CM_FORMAT_DESCRIPTION_BRIDGE_ERROR_INVALID_SLICE: OSStatus = -12719;
pub const K_CM_SAMPLE_BUFFER_ERROR_ALLOCATION_FAILED: OSStatus = -12730;

/// Translate a non-zero `OSStatus` / `CVReturn` from the frameworks this
/// crate binds into the symbolic constant name its public header
/// declares. Covers the error enums of `VideoToolbox/VTErrors.h`,
/// CoreMedia's `CMBlockBuffer.h` / `CMFormatDescription.h` /
/// `CMSampleBuffer.h`, and CoreVideo's `CVReturn.h` — i.e. every API
/// family the vtable calls. Returns `None` for codes outside those
/// enums (sub-codec-specific or private statuses).
pub fn os_status_name(status: OSStatus) -> Option<&'static str> {
    Some(match status {
        // VideoToolbox/VTErrors.h
        -12900 => "kVTPropertyNotSupportedErr",
        -12901 => "kVTPropertyReadOnlyErr",
        -12902 => "kVTParameterErr",
        -12903 => "kVTInvalidSessionErr",
        -12904 => "kVTAllocationFailedErr",
        -12905 => "kVTPixelTransferNotSupportedErr",
        -12906 => "kVTCouldNotFindVideoDecoderErr",
        -12907 => "kVTCouldNotCreateInstanceErr",
        -12908 => "kVTCouldNotFindVideoEncoderErr",
        -12909 => "kVTVideoDecoderBadDataErr",
        -12910 => "kVTVideoDecoderUnsupportedDataFormatErr",
        -12911 => "kVTVideoDecoderMalfunctionErr",
        -12912 => "kVTVideoEncoderMalfunctionErr",
        -12913 => "kVTVideoDecoderNotAvailableNowErr",
        -12914 => "kVTPixelRotationNotSupportedErr",
        -12915 => "kVTVideoEncoderNotAvailableNowErr",
        -12916 => "kVTFormatDescriptionChangeNotSupportedErr",
        -12917 => "kVTInsufficientSourceColorDataErr",
        -12918 => "kVTCouldNotCreateColorCorrectionDataErr",
        -12919 => "kVTColorSyncTransformConvertFailedErr",
        -12210 => "kVTVideoDecoderAuthorizationErr",
        -12211 => "kVTVideoEncoderAuthorizationErr",
        -12212 => "kVTColorCorrectionPixelTransferFailedErr",
        -12213 => "kVTMultiPassStorageIdentifierMismatchErr",
        -12214 => "kVTMultiPassStorageInvalidErr",
        -12215 => "kVTFrameSiloInvalidTimeStampErr",
        -12216 => "kVTFrameSiloInvalidTimeRangeErr",
        -12217 => "kVTCouldNotFindTemporalFilterErr",
        -12218 => "kVTPixelTransferNotPermittedErr",
        -12219 => "kVTColorCorrectionImageRotationFailedErr",
        -17690 => "kVTVideoDecoderRemovedErr",
        -17691 => "kVTSessionMalfunctionErr",
        -17692 => "kVTVideoDecoderNeedsRosettaErr",
        -17693 => "kVTVideoEncoderNeedsRosettaErr",
        -17694 => "kVTVideoDecoderReferenceMissingErr",
        -17695 => "kVTVideoDecoderCallbackMessagingErr",
        -17696 => "kVTVideoDecoderUnknownErr",
        -17697 => "kVTExtensionDisabledErr",
        -17698 => "kVTVideoEncoderMVHEVCVideoLayerIDsMismatchErr",
        -17699 => "kVTCouldNotOutputTaggedBufferGroupErr",
        -19510 => "kVTCouldNotFindExtensionErr",
        -19511 => "kVTExtensionConflictErr",
        -19512 => "kVTVideoEncoderAutoWhiteBalanceNotLockedErr",
        // MacErrors.h
        -8969 => "codecBadDataErr",
        // CoreMedia/CMBlockBuffer.h
        -12700 => "kCMBlockBufferStructureAllocationFailedErr",
        -12701 => "kCMBlockBufferBlockAllocationFailedErr",
        -12702 => "kCMBlockBufferBadCustomBlockSourceErr",
        -12703 => "kCMBlockBufferBadOffsetParameterErr",
        -12704 => "kCMBlockBufferBadLengthParameterErr",
        -12705 => "kCMBlockBufferBadPointerParameterErr",
        -12706 => "kCMBlockBufferEmptyBBufErr",
        -12707 => "kCMBlockBufferUnallocatedBlockErr",
        -12708 => "kCMBlockBufferInsufficientSpaceErr",
        // CoreMedia/CMFormatDescription.h
        -12710 => "kCMFormatDescriptionError_InvalidParameter",
        -12711 => "kCMFormatDescriptionError_AllocationFailed",
        -12712 => "kCMFormatDescriptionBridgeError_InvalidParameter",
        -12713 => "kCMFormatDescriptionBridgeError_AllocationFailed",
        -12714 => "kCMFormatDescriptionBridgeError_InvalidSerializedSampleDescription",
        -12715 => "kCMFormatDescriptionBridgeError_InvalidFormatDescription",
        -12716 => "kCMFormatDescriptionBridgeError_IncompatibleFormatDescription",
        -12717 => "kCMFormatDescriptionBridgeError_UnsupportedSampleDescriptionFlavor",
        -12719 => "kCMFormatDescriptionBridgeError_InvalidSlice",
        -12718 => "kCMFormatDescriptionError_ValueNotAvailable",
        // CoreMedia/CMSampleBuffer.h
        -12730 => "kCMSampleBufferError_AllocationFailed",
        -12731 => "kCMSampleBufferError_RequiredParameterMissing",
        -12732 => "kCMSampleBufferError_AlreadyHasDataBuffer",
        -12733 => "kCMSampleBufferError_BufferNotReady",
        -12734 => "kCMSampleBufferError_SampleIndexOutOfRange",
        -12735 => "kCMSampleBufferError_BufferHasNoSampleSizes",
        -12736 => "kCMSampleBufferError_BufferHasNoSampleTimingInfo",
        -12737 => "kCMSampleBufferError_ArrayTooSmall",
        -12738 => "kCMSampleBufferError_InvalidEntryCount",
        -12739 => "kCMSampleBufferError_CannotSubdivide",
        -12740 => "kCMSampleBufferError_SampleTimingInfoInvalid",
        -12741 => "kCMSampleBufferError_InvalidMediaTypeForOperation",
        -12742 => "kCMSampleBufferError_InvalidSampleData",
        -12743 => "kCMSampleBufferError_InvalidMediaFormat",
        -12744 => "kCMSampleBufferError_Invalidated",
        // CoreVideo/CVReturn.h
        -6660 => "kCVReturnError",
        -6661 => "kCVReturnInvalidArgument",
        -6662 => "kCVReturnAllocationFailed",
        -6663 => "kCVReturnUnsupported",
        -6670 => "kCVReturnInvalidDisplay",
        -6671 => "kCVReturnDisplayLinkAlreadyRunning",
        -6672 => "kCVReturnDisplayLinkNotRunning",
        -6673 => "kCVReturnDisplayLinkCallbacksNotSet",
        -6680 => "kCVReturnInvalidPixelFormat",
        -6681 => "kCVReturnInvalidSize",
        -6682 => "kCVReturnInvalidPixelBufferAttributes",
        -6683 => "kCVReturnPixelBufferNotOpenGLCompatible",
        -6684 => "kCVReturnPixelBufferNotMetalCompatible",
        -6689 => "kCVReturnWouldExceedAllocationThreshold",
        -6690 => "kCVReturnPoolAllocationFailed",
        -6691 => "kCVReturnInvalidPoolAttributes",
        -6692 => "kCVReturnRetry",
        _ => return None,
    })
}

/// Whether `status` means the session itself is gone — invalidated by the
/// system (sleep, a GPU or decoder-service restart), not refused over one
/// picture. Nothing sent to it afterwards can succeed.
pub fn is_session_lost(status: OSStatus) -> bool {
    matches!(
        os_status_name(status),
        Some(
            "kVTInvalidSessionErr"
                | "kVTVideoDecoderMalfunctionErr"
                | "kVTVideoDecoderRemovedErr"
                | "kVTSessionMalfunctionErr"
        )
    )
}

/// Render an `OSStatus` / `CVReturn` for error messages: the numeric
/// code plus the symbolic header name when known — e.g.
/// `-12909 (kVTVideoDecoderBadDataErr)` — or just the number otherwise.
pub fn describe_os_status(status: OSStatus) -> String {
    match os_status_name(status) {
        Some(name) => format!("{status} ({name})"),
        None => status.to_string(),
    }
}

// ─────────────────────────── CF helpers ───────────────────────────────────────

/// Create a CFString from a static Rust string via the vtable.
///
/// # Safety
/// Caller must call `cf_release` on the returned value when done.
pub unsafe fn cf_string(vt: &Vtable, s: &str) -> CFStringRef {
    let cstr = std::ffi::CString::new(s).unwrap();
    unsafe {
        (vt.cf_string_create)(
            std::ptr::null_mut(),
            cstr.as_ptr() as *const u8,
            K_CF_STRING_ENCODING_UTF8,
        )
    }
}

/// Create a CFNumber (i32) via the vtable.
///
/// # Safety
/// Caller must call `cf_release` on the returned value when done.
pub unsafe fn cf_number_i32(vt: &Vtable, v: i32) -> CFNumberRef {
    unsafe {
        (vt.cf_number_create)(
            std::ptr::null_mut(),
            K_CF_NUMBER_SI_NT32_TYPE,
            &v as *const i32 as *const _,
        )
    }
}

/// Create a CFNumber (Float32) via the vtable. Used to wrap the
/// `kVTCompressionPropertyKey_Quality` CFNumber, documented by Apple
/// as a Float in `[0.0, 1.0]` where higher values request higher
/// quality.
///
/// # Safety
/// Caller must call `cf_release` on the returned value when done.
pub unsafe fn cf_number_f32(vt: &Vtable, v: f32) -> CFNumberRef {
    unsafe {
        (vt.cf_number_create)(
            std::ptr::null_mut(),
            K_CF_NUMBER_FLOAT_32_TYPE,
            &v as *const f32 as *const _,
        )
    }
}

/// Create a CFNumber (Float64) via the vtable. Used to wrap the
/// `kVTCompressionPropertyKey_MaxKeyFrameIntervalDuration` value
/// (CFNumber\<seconds\>) and the `kVTCompressionPropertyKey_ExpectedFrameRate`
/// value (CFNumber, frames-per-second). Apple's `CFNumber.h` documents
/// `kCFNumberFloat64Type = 6` as a 64-bit IEEE-754 double; CoreFoundation
/// copies the value at the pointer at call time so the caller's `v` does
/// not need to outlive the call.
///
/// # Safety
/// Caller must call `cf_release` on the returned value when done.
pub unsafe fn cf_number_f64(vt: &Vtable, v: f64) -> CFNumberRef {
    unsafe {
        (vt.cf_number_create)(
            std::ptr::null_mut(),
            K_CF_NUMBER_FLOAT_64_TYPE,
            &v as *const f64 as *const _,
        )
    }
}

/// Create a `CFData` containing a copy of `bytes`.
///
/// Used to wrap the MPEG-4 Part 2 ESDS configuration blob (or any other
/// format-description-extension atom payload) into the form
/// `CMVideoFormatDescriptionCreate` accepts under its `extensions`
/// dictionary.
///
/// # Safety
/// Caller must call `cf_release` on the returned value when done. `bytes`
/// must be a valid byte slice; CoreFoundation copies the buffer so the
/// slice need not outlive the returned `CFData`.
pub unsafe fn cf_data(vt: &Vtable, bytes: &[u8]) -> CFDataRef {
    unsafe { (vt.cf_data_create)(std::ptr::null_mut(), bytes.as_ptr(), bytes.len() as i64) }
}

/// Create a `CFArray` of `CFType` elements (typically `CFNumber`).
///
/// Used by the `kVTCompressionPropertyKey_DataRateLimits` write path,
/// which per Apple's `VTCompressionProperties.h` takes a
/// `CFArray[CFNumber]` of alternating bytes-and-seconds entries
/// (`[bytes, seconds, bytes, seconds, ...]`).
///
/// The new array retains each element via `kCFTypeArrayCallBacks`, so
/// the caller must `cf_release` every element pointer it created
/// independently of the array itself (the array's retain pairs with the
/// release the array performs on its own destruction).
///
/// # Safety
/// `elements` must be a valid slice of `CFTypeRef`-compatible pointers
/// (each non-NULL and owned by the caller). Caller must call
/// `cf_release` on the returned array when done.
pub unsafe fn cf_array(vt: &Vtable, elements: &[CFTypeRef]) -> CFArrayRef {
    let values: Vec<*const c_void> = elements.iter().map(|&p| p as *const c_void).collect();
    unsafe {
        (vt.cf_array_create)(
            std::ptr::null_mut(),
            values.as_ptr(),
            elements.len() as i64,
            vt.cf_type_array_callbacks,
        )
    }
}

/// Create a one-entry `CFDictionary` with the `CFType` key/value
/// callbacks, so lookups compare keys with `CFEqual` (a runtime-created
/// `CFString` key matches the framework's own constant) and the
/// dictionary retains its key/value.
///
/// # Safety
/// `key` and `value` must be valid CF objects. Caller must `cf_release`
/// the returned dictionary when done (and still owns `key` / `value` —
/// the dictionary takes its own retains).
pub unsafe fn cf_dict1(vt: &Vtable, key: CFTypeRef, value: CFTypeRef) -> CFDictionaryRef {
    let keys: [*const c_void; 1] = [key as *const c_void];
    let vals: [*const c_void; 1] = [value as *const c_void];
    unsafe {
        (vt.cf_dict_create)(
            std::ptr::null_mut(),
            keys.as_ptr(),
            vals.as_ptr(),
            1,
            vt.cf_type_dict_key_callbacks,
            vt.cf_type_dict_value_callbacks,
        )
    }
}

/// Destination image-buffer attributes of a decompression session: the
/// requested `kCVPixelFormatType_*` (`pixel_format`, a `CFNumber`), and
/// — for a session whose buffers are handed out to the consumer
/// (`shareable`) — `kCVPixelBufferMetalCompatibilityKey = true`, so the
/// buffers the decoder allocates can be bound by a renderer as they
/// are. Without `shareable` this is exactly the one-entry dictionary
/// the decoders always passed.
///
/// # Safety
/// `pixel_format` must be a valid `CFNumber`. Caller must `cf_release`
/// the returned dictionary when done.
pub unsafe fn decode_destination_attributes(
    vt: &Vtable,
    pixel_format: CFTypeRef,
    shareable: bool,
) -> CFDictionaryRef {
    let metal = vt.cv_metal_compatibility_key.filter(|_| shareable);
    let Some(metal_key) = metal else {
        return unsafe { cf_dict1(vt, vt.cv_pixel_format_type_key, pixel_format) };
    };
    let keys: [*const c_void; 2] = [
        vt.cv_pixel_format_type_key as *const c_void,
        metal_key as *const c_void,
    ];
    let vals: [*const c_void; 2] = [
        pixel_format as *const c_void,
        vt.cf_boolean_true as *const c_void,
    ];
    unsafe {
        (vt.cf_dict_create)(
            std::ptr::null_mut(),
            keys.as_ptr(),
            vals.as_ptr(),
            2,
            vt.cf_type_dict_key_callbacks,
            vt.cf_type_dict_value_callbacks,
        )
    }
}

/// Create an empty CFDictionary (no entries) via the vtable.
///
/// # Safety
/// Caller must call `cf_release` on the returned value when done.
pub unsafe fn cf_empty_dict(vt: &Vtable) -> CFDictionaryRef {
    // kCFTypeDictionaryKeyCallBacks and kCFTypeDictionaryValueCallBacks
    // live in CoreFoundation as exported data symbols. We use NULL which
    // CoreFoundation accepts for an empty (0-entry) dictionary.
    unsafe {
        (vt.cf_dict_create)(
            std::ptr::null_mut(),
            std::ptr::null(),
            std::ptr::null(),
            0,
            std::ptr::null(),
            std::ptr::null(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Smoke test: every framework on this Mac loads cleanly.
    #[test]
    fn frameworks_load() {
        let fw = framework().expect("framework load");
        // Verify a stable VT entry point resolves so we know the
        // dyld cache served the right binary.
        // SAFETY: only the address is inspected — the symbols are never
        // called through these (deliberately wrong) zero-argument types.
        let vt_create = unsafe {
            fw.video_toolbox
                .get::<unsafe extern "C" fn()>("VTDecompressionSessionCreate")
                .expect("VTDecompressionSessionCreate symbol")
        };
        assert!(!vt_create.as_ptr().is_null());
        let cf_retain = unsafe {
            fw.core_foundation
                .get::<unsafe extern "C" fn()>("CFRetain")
                .expect("CFRetain symbol")
        };
        assert!(!cf_retain.as_ptr().is_null());
        // A symbol that does not exist is reported as such, not as a
        // null address or a panic.
        let missing = unsafe {
            fw.core_foundation
                .get::<unsafe extern "C" fn()>("OxideAVNoSuchSymbol")
        };
        assert!(matches!(missing, Err(dlsym::Error::SymbolNotFound { .. })));
    }

    /// Verify the full vtable resolves all symbols.
    #[test]
    fn vtable_resolves() {
        vtable().expect("vtable load");
    }

    /// The optional resolver answers `None` for a symbol the framework
    /// does not export (the shape an older OS presents) instead of
    /// failing, and `Some` for one it does.
    #[test]
    fn optional_symbol_absent_and_present() {
        let fw = framework().expect("framework load");
        // SAFETY: the first name does not exist; the second is resolved
        // with its header signature and never called.
        let missing = unsafe {
            optional_symbol::<FnVTRegisterSupplementalVideoDecoderIfAvailable>(
                &fw.video_toolbox,
                "VTOxideAVNoSuchSupplementalEntryPoint",
            )
        };
        assert!(missing.is_none());
        let present = unsafe {
            optional_symbol::<FnVTDecompressionSessionInvalidate>(
                &fw.video_toolbox,
                "VTDecompressionSessionInvalidate",
            )
        };
        assert!(present.is_some());
    }

    static FAKE_REGISTER_CALLS: std::sync::Mutex<Vec<u32>> = std::sync::Mutex::new(Vec::new());

    unsafe extern "C" fn fake_register(codec_type: u32) {
        FAKE_REGISTER_CALLS.lock().unwrap().push(codec_type);
    }

    /// The gate calls the entry point exactly once per listed codec type,
    /// never for an unlisted one, and never when the entry point is
    /// missing — in which case it reports `Unavailable` and a later call
    /// with the entry point present still registers.
    #[test]
    fn supplemental_gate_once_per_codec_type() {
        let gate = SupplementalRequests::new();
        let vp9 = K_CM_VIDEO_CODEC_TYPE_VP9;
        let av1 = K_CM_VIDEO_CODEC_TYPE_AV1;
        let h264 = u32::from_be_bytes(*b"avc1");

        assert_eq!(gate.ensure(None, vp9), SupplementalDecoder::Unavailable);
        assert_eq!(gate.ensure(None, h264), SupplementalDecoder::NotApplicable);
        assert!(FAKE_REGISTER_CALLS.lock().unwrap().is_empty());

        let f = Some(fake_register as FnVTRegisterSupplementalVideoDecoderIfAvailable);
        assert_eq!(gate.ensure(f, vp9), SupplementalDecoder::Requested);
        assert_eq!(gate.ensure(f, vp9), SupplementalDecoder::Requested);
        assert_eq!(gate.ensure(f, h264), SupplementalDecoder::NotApplicable);
        assert_eq!(*FAKE_REGISTER_CALLS.lock().unwrap(), [vp9]);
        assert_eq!(gate.ensure(f, av1), SupplementalDecoder::Requested);
        assert_eq!(gate.ensure(f, av1), SupplementalDecoder::Requested);
        assert_eq!(*FAKE_REGISTER_CALLS.lock().unwrap(), [vp9, av1]);
    }

    /// Concurrent first requests collapse into one framework call.
    #[test]
    fn supplemental_gate_is_race_free() {
        static CALLS: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
        unsafe extern "C" fn counting(_codec_type: u32) {
            CALLS.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        }
        let gate = SupplementalRequests::new();
        std::thread::scope(|s| {
            for _ in 0..8 {
                s.spawn(|| {
                    gate.ensure(
                        Some(counting as FnVTRegisterSupplementalVideoDecoderIfAvailable),
                        K_CM_VIDEO_CODEC_TYPE_VP9,
                    )
                });
            }
        });
        assert_eq!(CALLS.load(std::sync::atomic::Ordering::SeqCst), 1);
    }

    /// The process-wide entry never errors or panics, whichever way the
    /// running system answers, and is idempotent.
    #[test]
    fn ensure_supplemental_decoder_degrades_cleanly() {
        let vt = vtable().expect("vtable load");
        let expected = if vt.vt_register_supplemental_decoder.is_some() {
            SupplementalDecoder::Requested
        } else {
            SupplementalDecoder::Unavailable
        };
        for codec_type in SUPPLEMENTAL_DECODER_CODEC_TYPES {
            assert_eq!(ensure_supplemental_decoder(codec_type), expected);
            assert_eq!(ensure_supplemental_decoder(codec_type), expected);
            // Probe result is host-dependent; only its availability is
            // tied to the symbol.
            assert_eq!(
                hardware_decode_supported(codec_type).is_some(),
                vt.vt_is_hw_decode_supported.is_some()
            );
        }
        assert_eq!(
            ensure_supplemental_decoder(u32::from_be_bytes(*b"jpeg")),
            SupplementalDecoder::NotApplicable
        );
    }

    /// `CMTime::make` produces a valid time; `CMTime::invalid()` is the
    /// all-zero `kCMTimeInvalid` struct (flags bit 0 clear). Per
    /// CoreMedia's `CMTime.h`, `kCMTimeFlags_Valid` "must be set, or the
    /// CMTime is considered invalid" — a sentinel *value* (e.g.
    /// `i64::MIN`) with the Valid flag set is NOT an invalid time.
    #[test]
    fn cmtime_validity_flags() {
        let t = CMTime::make(42, 1_000_000);
        assert!(t.is_valid());
        assert_eq!(t.value, 42);
        assert_eq!(t.timescale, 1_000_000);
        assert_eq!(t.flags, K_CM_TIME_FLAGS_VALID);
        assert_eq!(t.epoch, 0);

        let inv = CMTime::invalid();
        assert!(!inv.is_valid());
        assert_eq!(inv.value, 0);
        assert_eq!(inv.timescale, 0);
        assert_eq!(inv.flags, 0);
        assert_eq!(inv.epoch, 0);

        assert!(CMTime::zero().is_valid());

        assert_eq!(t.ticks(1_000_000), Some(42));
        assert_eq!(CMTime::make(-3, 25).ticks(1_000_000), Some(-120_000));
        assert_eq!(CMTime::make(i64::MAX, 1).ticks(1_000_000), None);
        assert_eq!(inv.ticks(1_000_000), None);
        // kCMTimeFlags_Indefinite: valid, but not a number.
        let indefinite = CMTime {
            flags: K_CM_TIME_FLAGS_VALID | 1 << 4,
            ..t
        };
        assert_eq!(indefinite.ticks(1_000_000), None);
    }

    /// The default sample-timing template carries an *invalid* decode
    /// timestamp (unknown DTS), not a "valid" `i64::MIN` sentinel.
    #[test]
    fn sample_timing_dts_is_invalid_time() {
        let timing = CMSampleTimingInfo::zero();
        assert!(timing.duration.is_valid());
        assert!(timing.presentation_time_stamp.is_valid());
        assert!(!timing.decode_time_stamp.is_valid());
    }

    /// Spot-check the OSStatus name table across all four framework
    /// error enums it covers, plus the unknown-code fallback.
    #[test]
    fn os_status_names() {
        // VTErrors.h
        assert_eq!(os_status_name(-12909), Some("kVTVideoDecoderBadDataErr"));
        assert_eq!(
            os_status_name(-12906),
            Some("kVTCouldNotFindVideoDecoderErr")
        );
        assert_eq!(os_status_name(-12900), Some("kVTPropertyNotSupportedErr"));
        assert_eq!(
            os_status_name(-17692),
            Some("kVTVideoDecoderNeedsRosettaErr")
        );
        // CMBlockBuffer.h / CMSampleBuffer.h / CMFormatDescription.h
        assert_eq!(
            os_status_name(-12700),
            Some("kCMBlockBufferStructureAllocationFailedErr")
        );
        assert_eq!(
            os_status_name(-12731),
            Some("kCMSampleBufferError_RequiredParameterMissing")
        );
        assert_eq!(
            os_status_name(-12710),
            Some("kCMFormatDescriptionError_InvalidParameter")
        );
        // CVReturn.h
        assert_eq!(os_status_name(-6661), Some("kCVReturnInvalidArgument"));
        assert_eq!(os_status_name(-6680), Some("kCVReturnInvalidPixelFormat"));
        // Unknown codes have no name.
        assert_eq!(os_status_name(0), None);
        assert_eq!(os_status_name(-1), None);
        assert_eq!(os_status_name(-99999), None);

        // Named constants agree with the table.
        assert_eq!(os_status_name(K_VT_PARAMETER_ERR), Some("kVTParameterErr"));
        assert_eq!(
            os_status_name(K_VT_VIDEO_ENCODER_NOT_AVAILABLE_NOW_ERR),
            Some("kVTVideoEncoderNotAvailableNowErr")
        );
    }

    /// The CFBoolean singletons and CFType dictionary callbacks resolve
    /// to distinct non-null process-lifetime pointers.
    #[test]
    fn cf_data_symbols_resolve() {
        let vt = vtable().expect("vtable load");
        assert!(!vt.cf_boolean_true.is_null());
        assert!(!vt.cf_boolean_false.is_null());
        assert_ne!(vt.cf_boolean_true, vt.cf_boolean_false);
        assert!(!vt.cf_type_dict_key_callbacks.is_null());
        assert!(!vt.cf_type_dict_value_callbacks.is_null());
        assert_ne!(
            vt.cf_type_dict_key_callbacks,
            vt.cf_type_dict_value_callbacks
        );
    }

    /// `describe_os_status` renders `code (kName)` for known codes and
    /// the bare number otherwise.
    #[test]
    fn describe_os_status_format() {
        assert_eq!(
            describe_os_status(-12909),
            "-12909 (kVTVideoDecoderBadDataErr)"
        );
        assert_eq!(describe_os_status(-42), "-42");
    }
}
