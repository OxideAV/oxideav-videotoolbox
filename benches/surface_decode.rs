//! What a decoded picture costs on its way out of VideoToolbox: copied
//! into a `VideoFrame` (the default), handed out as the `CVPixelBuffer`
//! it was decoded into (`CV_PIXEL_BUFFER_SURFACE`), and handed out and
//! then read back.
//!
//! Streams are made on the spot — 8-bit H.264 and HEVC with this
//! crate's own encoders, 10-bit HEVC with `ffmpeg` as a black-box
//! producer when it is installed — at 1920×1080 and 3840×2160, and
//! decoded on this host's VideoToolbox. Three modes:
//!
//! * `copy`     — default parameters: `Frame::Video`, dropped;
//! * `surface`  — surfaces asked for: `Frame::Surface`, dropped (what a
//!   consumer that presents the buffer itself pays);
//! * `readback` — surfaces asked for, each read back with
//!   `to_video_frame()` (what a consumer pays that asked and then
//!   needs the bytes after all — the same work as `copy`).
//!
//! Per mode the best of three passes is reported, per picture:
//!
//! * **wall** milliseconds — decode included. The default path copies
//!   on VideoToolbox's callback thread while the chip decodes the next
//!   picture, so the copy shows only partly here;
//! * **cpu** milliseconds — processor time of the whole process
//!   (`getrusage`), where the copy shows in full;
//! * **call** — the time spent inside `to_video_frame()` alone
//!   (`readback` mode): the cost of one copy of the picture.
//!
//! No harness and no dependencies: prints a table. Run with
//!     cargo bench -p oxideav-videotoolbox --bench surface_decode
//! Nothing is measured (and nothing fails) where VideoToolbox is
//! unavailable.

#[cfg(all(target_os = "macos", feature = "registry"))]
mod bench {
    use std::path::PathBuf;
    use std::process::Command;
    use std::time::Instant;

    use oxideav_core::{
        CodecId, CodecParameters, Decoder, Encoder, Error, Frame, Packet, TimeBase, VideoFrame,
        VideoPlane,
    };
    use oxideav_videotoolbox::decoder::{NalCodec, NalVtDecoder, annex_b_nals, split_access_units};
    use oxideav_videotoolbox::{CV_PIXEL_BUFFER_SURFACE, encoder, sys};

    const FRAMES: usize = 48;
    const PASSES: usize = 3;

    /// `struct timeval` / the head of `struct rusage` (`sys/resource.h`).
    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct TimeVal {
        sec: i64,
        usec: i32,
    }

    #[repr(C)]
    #[derive(Default)]
    struct RUsage {
        user: TimeVal,
        system: TimeVal,
        rest: [i64; 14],
    }

    unsafe extern "C" {
        fn getrusage(who: i32, usage: *mut RUsage) -> i32;
    }

    /// Processor seconds (user + system) this process has used.
    fn cpu_seconds() -> f64 {
        let mut u = RUsage::default();
        // SAFETY: `RUSAGE_SELF` (0) and a struct of the header's layout.
        unsafe { getrusage(0, &mut u) };
        let secs = |t: TimeVal| t.sec as f64 + t.usec as f64 / 1e6;
        secs(u.user) + secs(u.system)
    }

    /// One pass: per-picture figures.
    struct Pass {
        wall_ms: f64,
        cpu_ms: f64,
        /// Inside `to_video_frame()` (`Mode::Readback`).
        call_ms: f64,
        picture_bytes: usize,
    }

    /// A moving diagonal ramp with some texture, 4:2:0 8-bit.
    fn picture(w: usize, h: usize, n: usize) -> VideoFrame {
        let (cw, ch) = (w.div_ceil(2), h.div_ceil(2));
        let mut y = vec![0u8; w * h];
        for (r, row) in y.chunks_exact_mut(w).enumerate() {
            for (c, px) in row.iter_mut().enumerate() {
                let ramp = (c + r / 2 + n * 4) / 8;
                let grain = ((c * 31 + r * 17 + n * 7) % 13) as u8;
                *px = 16 + (ramp % 200) as u8 + grain;
            }
        }
        VideoFrame {
            pts: Some(n as i64),
            planes: vec![
                VideoPlane { stride: w, data: y },
                VideoPlane {
                    stride: cw,
                    data: vec![(100 + n % 50) as u8; cw * ch],
                },
                VideoPlane {
                    stride: cw,
                    data: vec![(150 - n % 50) as u8; cw * ch],
                },
            ],
        }
    }

    /// Encode `FRAMES` pictures with this crate's encoder.
    fn encode(codec: NalCodec, w: usize, h: usize) -> Result<Vec<Packet>, Error> {
        let id = if codec == NalCodec::H264 {
            "h264"
        } else {
            "hevc"
        };
        let mut p = CodecParameters::video(CodecId::new(id));
        p.width = Some(w as u32);
        p.height = Some(h as u32);
        p.pixel_format = Some(oxideav_core::PixelFormat::Yuv420P);
        p.bit_rate = Some(if w > 1920 { 40_000_000 } else { 12_000_000 });
        let mut enc: Box<dyn Encoder> = if codec == NalCodec::H264 {
            encoder::make_h264_encoder(&p)?
        } else {
            encoder::make_hevc_encoder(&p)?
        };
        let mut packets = Vec::new();
        let mut take = |enc: &mut Box<dyn Encoder>| {
            while let Ok(pkt) = enc.receive_packet() {
                packets.push(pkt);
            }
        };
        for n in 0..FRAMES {
            enc.send_frame(&Frame::Video(picture(w, h, n)))?;
            take(&mut enc);
        }
        enc.flush()?;
        take(&mut enc);
        Ok(packets)
    }

    /// 10-bit HEVC from the black-box producer, when it is installed.
    fn encode_10_bit(w: usize, h: usize) -> Option<Vec<Packet>> {
        let ffmpeg = [
            "/opt/homebrew/bin/ffmpeg",
            "/usr/local/bin/ffmpeg",
            "ffmpeg",
        ]
        .into_iter()
        .map(PathBuf::from)
        .find(|p| Command::new(p).arg("-version").output().is_ok())?;
        let out = std::env::temp_dir().join(format!(
            "oxideav-vt-surface-bench-{}-{w}x{h}.hevc",
            std::process::id()
        ));
        let status = Command::new(ffmpeg)
            .args([
                "-hide_banner",
                "-loglevel",
                "error",
                "-y",
                "-f",
                "lavfi",
                "-i",
            ])
            .arg(format!("testsrc2=size={w}x{h}:rate=30"))
            .args(["-frames:v", &FRAMES.to_string(), "-pix_fmt", "p010le"])
            .args(["-c:v", "hevc_videotoolbox", "-profile:v", "main10"])
            .args(["-b:v", "40M", "-f", "hevc"])
            .arg(&out)
            .status()
            .ok()?;
        let es = std::fs::read(&out).ok();
        let _ = std::fs::remove_file(&out);
        if !status.success() {
            return None;
        }
        let es = es?;
        let nals = annex_b_nals(&es);
        let packets: Vec<Packet> = split_access_units(NalCodec::Hevc, &nals)
            .into_iter()
            .enumerate()
            .map(|(i, unit)| {
                let mut data = Vec::new();
                for nal in unit {
                    data.extend_from_slice(&[0, 0, 0, 1]);
                    data.extend_from_slice(nal);
                }
                Packet::new(0, TimeBase::new(1, 30), data).with_pts(i as i64)
            })
            .collect();
        (!packets.is_empty()).then_some(packets)
    }

    #[derive(Clone, Copy, PartialEq)]
    enum Mode {
        Copy,
        Surface,
        Readback,
    }

    fn pass(codec: NalCodec, id: &str, packets: &[Packet], mode: Mode) -> Result<Pass, Error> {
        let mut params = CodecParameters::video(CodecId::new(id));
        if mode != Mode::Copy {
            params = params.with_accepted_surfaces([CV_PIXEL_BUFFER_SURFACE]);
        }
        let mut dec = NalVtDecoder::make(codec, &params)?;
        let (mut pictures, mut bytes, mut in_call) = (0usize, 0usize, 0f64);
        let mut drain = |dec: &mut Box<dyn Decoder>| -> Result<(), Error> {
            loop {
                match dec.receive_frame() {
                    Ok(Frame::Video(v)) => {
                        assert!(mode == Mode::Copy, "asked for surfaces");
                        pictures += 1;
                        bytes += v.planes.iter().map(|p| p.data.len()).sum::<usize>();
                    }
                    Ok(Frame::Surface(s)) => {
                        assert!(mode != Mode::Copy, "nobody asked for a surface");
                        pictures += 1;
                        if mode == Mode::Readback {
                            let t = Instant::now();
                            let v = s.to_video_frame()?;
                            in_call += t.elapsed().as_secs_f64();
                            bytes += v.planes.iter().map(|p| p.data.len()).sum::<usize>();
                        }
                    }
                    Ok(_) => {}
                    Err(Error::NeedMore) | Err(Error::Eof) => return Ok(()),
                    Err(e) => return Err(e),
                }
            }
        };
        let (start, cpu) = (Instant::now(), cpu_seconds());
        for p in packets {
            dec.send_packet(p)?;
            drain(&mut dec)?;
        }
        dec.flush()?;
        drain(&mut dec)?;
        let (wall, cpu) = (start.elapsed().as_secs_f64(), cpu_seconds() - cpu);
        if pictures == 0 {
            return Err(Error::other("no picture decoded"));
        }
        let per = |secs: f64| secs * 1000.0 / pictures as f64;
        Ok(Pass {
            wall_ms: per(wall),
            cpu_ms: per(cpu),
            call_ms: per(in_call),
            picture_bytes: bytes / pictures,
        })
    }

    fn measure(label: &str, codec: NalCodec, id: &str, packets: &[Packet]) {
        let (mut wall, mut cpu) = ([f64::INFINITY; 3], [f64::INFINITY; 3]);
        let (mut call, mut picture_bytes) = (f64::INFINITY, 0);
        for (m, mode) in [Mode::Copy, Mode::Surface, Mode::Readback]
            .into_iter()
            .enumerate()
        {
            for _ in 0..PASSES {
                match pass(codec, id, packets, mode) {
                    Ok(p) => {
                        wall[m] = wall[m].min(p.wall_ms);
                        cpu[m] = cpu[m].min(p.cpu_ms);
                        if mode == Mode::Readback {
                            call = call.min(p.call_ms);
                        }
                        picture_bytes = picture_bytes.max(p.picture_bytes);
                    }
                    Err(e) => {
                        println!("{label:<22} unavailable ({e})");
                        return;
                    }
                }
            }
        }
        println!(
            "{label:<22} {:>6.2} MB | wall {:>6.3} {:>6.3} {:>6.3} | cpu {:>6.3} {:>6.3} {:>6.3} | call {:>6.3}",
            picture_bytes as f64 / 1e6,
            wall[0],
            wall[1],
            wall[2],
            cpu[0],
            cpu[1],
            cpu[2],
            call,
        );
    }

    pub fn main() {
        if sys::vtable().is_err() {
            println!("VideoToolbox framework unavailable; nothing measured");
            return;
        }
        println!("ms per picture, best of {PASSES} passes over {FRAMES} pictures");
        println!(
            "{:<22} {:>9} | wall {:>6} {:>6} {:>6} | cpu {:>6} {:>6} {:>6} | to_video_frame",
            "stream", "picture", "copy", "surf", "rdback", "copy", "surf", "rdback",
        );
        for (w, h) in [(1920usize, 1080usize), (3840, 2160)] {
            for (codec, id) in [(NalCodec::H264, "h264"), (NalCodec::Hevc, "hevc")] {
                let label = format!("{id} 8-bit {w}x{h}");
                match encode(codec, w, h) {
                    Ok(packets) if !packets.is_empty() => measure(&label, codec, id, &packets),
                    Ok(_) => println!("{label:<22} encoder produced nothing"),
                    Err(e) => println!("{label:<22} no encoder here ({e})"),
                }
            }
            let label = format!("hevc 10-bit {w}x{h}");
            match encode_10_bit(w, h) {
                Some(packets) => measure(&label, NalCodec::Hevc, "hevc", &packets),
                None => println!("{label:<22} no black-box 10-bit producer here"),
            }
        }
    }
}

fn main() {
    #[cfg(all(target_os = "macos", feature = "registry"))]
    bench::main();
}
