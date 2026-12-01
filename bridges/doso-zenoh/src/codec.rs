//! Compact binary framing & metadata/error attachment codecs for DOSO Zenoh transport.
//!
//! Wire format on Zenoh is **pure Protobuf bytes** (`ZBytes`) with zero HTTP/2 headers.
//! Metadata (such as `x-api-key`, `authorization`, `grpc-path`, `doso-sid`, `doso-timeout-ms`)
//! travels in Zenoh's native `attachment` field as length-prefixed UTF-8 key-value pairs.

use std::collections::BTreeMap;

use anyhow::{bail, Result};
use bytes::{BufMut, Bytes, BytesMut};
use http_body_util::BodyExt;
use tonic::Status;

pub const ATTACH_GRPC_PATH: &str = "p";
pub const ATTACH_API_KEY: &str = "k";
pub const ATTACH_AUTHORIZATION: &str = "a";
pub const ATTACH_SESSION_ID: &str = "s";
pub const ATTACH_SESSION_TOKEN: &str = "st";
pub const ATTACH_TIMEOUT_MS: &str = "t";
pub const ATTACH_STREAM_END: &str = "e";
pub const ATTACH_ERR_CODE: &str = "c";
pub const ATTACH_PING: &str = "h";
pub const ATTACH_HAS_FIRST_FRAME: &str = "f";

/// Magic prefix tagging DOSO binary-encoded `tonic::Status` error replies so they are never
/// confused with Zenoh's built-in `ZENOH_STRING` `"Timeout"` `ReplyError`.
pub const STATUS_ERROR_MAGIC: &[u8; 4] = b"DSZ1";

/// Safety ceiling for a single unary/streamed Protobuf message (comfortably covers 25 MiB `Maps.Grid`).
pub const MAX_UNARY_MESSAGE_BYTES: usize = 64 * 1024 * 1024;
/// Safety ceiling per attachment key/value string.
pub const MAX_ATTACHMENT_FIELD_BYTES: usize = 1024 * 1024;
/// Safety ceiling for encoded gRPC error message text.
pub const MAX_STATUS_MESSAGE_BYTES: usize = 1024 * 1024;
/// Safety ceiling for `doso-error-bin` binary detail payload.
pub const MAX_STATUS_DETAIL_BYTES: usize = 1024 * 1024;

/// Constant-time byte-slice comparison (fixed-time over `max(a.len(), b.len())`).
pub fn constant_time_eq(a: &[u8], b: &[u8]) -> bool {
    let mut diff = a.len() ^ b.len();
    let max_len = a.len().max(b.len());
    for i in 0..max_len {
        let x = a.get(i).copied().unwrap_or(0);
        let y = b.get(i).copied().unwrap_or(0);
        diff |= usize::from(x ^ y);
    }
    diff == 0
}

/// Truncate a UTF-8 string to at most `max_bytes` without ever splitting a multi-byte codepoint.
pub fn truncate_utf8(s: &str, max_bytes: usize) -> &str {
    if s.len() <= max_bytes {
        return s;
    }
    let mut end = max_bytes;
    while end > 0 && !s.is_char_boundary(end) {
        end -= 1;
    }
    &s[..end]
}

/// Encode a single raw Protobuf payload into a 5-byte gRPC uncompressed frame (`[0, len_be_u32, bytes]`).
pub fn encode_grpc_frame(proto_bytes: &[u8]) -> Bytes {
    let len = u32::try_from(proto_bytes.len()).expect("gRPC frame exceeds u32::MAX bytes");
    let mut buf = BytesMut::with_capacity(5 + proto_bytes.len());
    buf.put_u8(0);
    buf.put_u32(len);
    buf.put_slice(proto_bytes);
    buf.freeze()
}

/// Extract the first raw Protobuf message from a gRPC-framed buffer.
pub fn decode_single_grpc_frame(framed: &[u8]) -> Result<Vec<u8>> {
    if framed.is_empty() {
        return Ok(Vec::new());
    }
    if framed.len() < 5 {
        bail!("truncated gRPC frame header ({} bytes)", framed.len());
    }
    if framed[0] != 0 {
        bail!("compressed gRPC frames are not supported over Zenoh");
    }
    let len = u32::from_be_bytes([framed[1], framed[2], framed[3], framed[4]]) as usize;
    if len > MAX_UNARY_MESSAGE_BYTES {
        bail!("gRPC frame length {len} exceeds maximum {MAX_UNARY_MESSAGE_BYTES} bytes");
    }
    let total = len
        .checked_add(5)
        .ok_or_else(|| anyhow::anyhow!("gRPC frame length overflow"))?;
    if framed.len() < total {
        bail!(
            "truncated gRPC frame body: need {}, got {}",
            total,
            framed.len()
        );
    }
    Ok(framed[5..total].to_vec())
}

/// Incremental gRPC frame splitter for streaming bodies.
#[derive(Default)]
pub struct GrpcFrameSplitter {
    buf: BytesMut,
}

impl GrpcFrameSplitter {
    pub fn push(&mut self, chunk: &[u8]) {
        self.buf.extend_from_slice(chunk);
    }

    /// Pop the next complete raw Protobuf payload if available.
    pub fn next_frame(&mut self) -> Result<Option<Vec<u8>>> {
        if self.buf.len() < 5 {
            return Ok(None);
        }
        if self.buf[0] != 0 {
            bail!("compressed gRPC frames are not supported over Zenoh");
        }
        let len = u32::from_be_bytes([self.buf[1], self.buf[2], self.buf[3], self.buf[4]]) as usize;
        if len > MAX_UNARY_MESSAGE_BYTES {
            bail!("gRPC frame length {len} exceeds maximum {MAX_UNARY_MESSAGE_BYTES} bytes");
        }
        let total = len
            .checked_add(5)
            .ok_or_else(|| anyhow::anyhow!("gRPC frame length overflow"))?;
        if self.buf.len() < total {
            return Ok(None);
        }
        let frame = self.buf.split_to(total);
        Ok(Some(frame[5..].to_vec()))
    }
}

/// Collect a `tonic::body::Body` completely (enforcing [`MAX_UNARY_MESSAGE_BYTES`]) and strip
/// the 5-byte gRPC frame prefix -> raw Protobuf bytes.
pub async fn collect_unary_proto(mut body: tonic::body::Body) -> Result<Vec<u8>> {
    let max_framed = MAX_UNARY_MESSAGE_BYTES + 5;
    let mut buf = BytesMut::new();
    while let Some(frame_res) = body.frame().await {
        let frame =
            frame_res.map_err(|e| anyhow::anyhow!("failed collecting request body: {e}"))?;
        if let Some(data) = frame.data_ref() {
            let new_len = buf
                .len()
                .checked_add(data.len())
                .ok_or_else(|| anyhow::anyhow!("request body length overflow"))?;
            if new_len > max_framed {
                bail!(
                    "request body exceeds maximum allowed size ({MAX_UNARY_MESSAGE_BYTES} bytes)"
                );
            }
            buf.extend_from_slice(data);
        }
    }
    decode_single_grpc_frame(&buf)
}

/// Encode key-value metadata pairs into length-prefixed binary bytes (`u32` LE lengths)
/// for Zenoh attachments, safely capping oversized values on UTF-8 char boundaries.
pub fn encode_attachment(pairs: &[(&str, &str)]) -> Vec<u8> {
    let mut out = Vec::with_capacity(64);
    for (k, v) in pairs {
        if v.is_empty() {
            continue;
        }
        let ks = truncate_utf8(k, MAX_ATTACHMENT_FIELD_BYTES);
        let vs = truncate_utf8(v, MAX_ATTACHMENT_FIELD_BYTES);
        let kb = ks.as_bytes();
        let vb = vs.as_bytes();
        out.extend_from_slice(&(kb.len() as u32).to_le_bytes());
        out.extend_from_slice(kb);
        out.extend_from_slice(&(vb.len() as u32).to_le_bytes());
        out.extend_from_slice(vb);
    }
    out
}

/// Decode Zenoh attachment bytes back into string key-value map.
pub fn decode_attachment(bytes: &[u8]) -> BTreeMap<String, String> {
    let mut map = BTreeMap::new();
    let mut pos = 0usize;
    while let Some(klen_end) = pos.checked_add(4) {
        if klen_end > bytes.len() {
            break;
        }
        let klen = u32::from_le_bytes([bytes[pos], bytes[pos + 1], bytes[pos + 2], bytes[pos + 3]])
            as usize;
        pos = klen_end;
        let Some(key_end) = pos.checked_add(klen) else {
            break;
        };
        let Some(vlen_end) = key_end.checked_add(4) else {
            break;
        };
        if vlen_end > bytes.len() {
            break;
        }
        let key = String::from_utf8_lossy(&bytes[pos..key_end]).into_owned();
        let vlen = u32::from_le_bytes([
            bytes[key_end],
            bytes[key_end + 1],
            bytes[key_end + 2],
            bytes[key_end + 3],
        ]) as usize;
        pos = vlen_end;
        let Some(val_end) = pos.checked_add(vlen) else {
            break;
        };
        if val_end > bytes.len() {
            break;
        }
        let val = String::from_utf8_lossy(&bytes[pos..val_end]).into_owned();
        pos = val_end;
        map.insert(key, val);
    }
    map
}

/// Encode a `tonic::Status` (including optional `doso-error-bin` binary detail) into
/// `[b"DSZ1"][code_u8][msg_len_u32_le][msg_utf8][detail_len_u32_le][detail_bin]`.
pub fn encode_status_error(status: &Status) -> Vec<u8> {
    let msg = truncate_utf8(status.message(), MAX_STATUS_MESSAGE_BYTES).as_bytes();
    let detail_bytes = status
        .metadata()
        .get_bin("doso-error-bin")
        .and_then(|v| v.to_bytes().ok());
    // Never slice Protobuf bytes mid-wire; omit detail only if it exceeds the 1 MiB ceiling.
    let detail_slice = detail_bytes
        .as_deref()
        .filter(|d| d.len() <= MAX_STATUS_DETAIL_BYTES)
        .unwrap_or(&[]);

    let mut out = Vec::with_capacity(4 + 1 + 4 + msg.len() + 4 + detail_slice.len());
    out.extend_from_slice(STATUS_ERROR_MAGIC);
    out.push(status.code() as u8);
    out.extend_from_slice(&(msg.len() as u32).to_le_bytes());
    out.extend_from_slice(msg);
    out.extend_from_slice(&(detail_slice.len() as u32).to_le_bytes());
    out.extend_from_slice(detail_slice);
    out
}

/// Decode Zenoh error payload back into a `tonic::Status` (preserving `doso-error-bin` if present).
///
/// Recognizes the `DSZ1` binary header as well as Zenoh's built-in `"Timeout"` string error.
pub fn decode_status_error(bytes: &[u8]) -> Status {
    if bytes.is_empty() {
        return Status::unknown("empty zenoh error reply");
    }
    if let Some(rest) = bytes.strip_prefix(STATUS_ERROR_MAGIC) {
        if rest.is_empty() {
            return Status::unknown("truncated zenoh error reply");
        }
        let code = tonic::Code::from_i32(i32::from(rest[0]));
        if rest.len() < 5 {
            return Status::new(code, String::from_utf8_lossy(&rest[1..]).into_owned());
        }
        let msg_len = u32::from_le_bytes([rest[1], rest[2], rest[3], rest[4]]) as usize;
        let Some(msg_end) = 5usize.checked_add(msg_len) else {
            return Status::new(code, "malformed zenoh error length");
        };
        if msg_end > rest.len() {
            return Status::new(code, "truncated zenoh error message");
        }
        let message = String::from_utf8_lossy(&rest[5..msg_end]).into_owned();
        let mut status = Status::new(code, message);
        if let Some(dlen_end) = msg_end.checked_add(4) {
            if dlen_end <= rest.len() {
                let detail_len = u32::from_le_bytes([
                    rest[msg_end],
                    rest[msg_end + 1],
                    rest[msg_end + 2],
                    rest[msg_end + 3],
                ]) as usize;
                if let Some(detail_end) = dlen_end.checked_add(detail_len) {
                    if detail_len > 0 && detail_end <= rest.len() {
                        status.metadata_mut().insert_bin(
                            "doso-error-bin",
                            tonic::metadata::MetadataValue::from_bytes(&rest[dlen_end..detail_end]),
                        );
                    }
                }
            }
        }
        return status;
    }

    let text = String::from_utf8_lossy(bytes);
    if text.trim().eq_ignore_ascii_case("timeout") {
        return Status::deadline_exceeded("Zenoh RPC timed out");
    }
    Status::unavailable(format!("zenoh reply error: {text}"))
}

/// Decode a Zenoh [`zenoh::query::ReplyError`] into a [`tonic::Status`], distinguishing
/// Zenoh's built-in `ZENOH_STRING` `"Timeout"` reply from DOSO's binary-encoded status replies.
pub fn decode_reply_error(err: &zenoh::query::ReplyError) -> Status {
    let payload = err.payload().to_bytes();
    if payload.starts_with(STATUS_ERROR_MAGIC) {
        return decode_status_error(&payload);
    }
    if *err.encoding() == zenoh::bytes::Encoding::ZENOH_STRING
        || payload.as_ref().eq_ignore_ascii_case(b"timeout")
    {
        let text = String::from_utf8_lossy(&payload);
        if text.trim().eq_ignore_ascii_case("timeout") {
            return Status::deadline_exceeded("Zenoh RPC timed out");
        }
        return Status::unavailable(format!("zenoh reply error: {text}"));
    }
    decode_status_error(&payload)
}

/// Parse gRPC `grpc-timeout` header (e.g. `10000m`, `10S`, `500000u`) into milliseconds.
pub fn parse_grpc_timeout_ms(raw: &str) -> Option<u64> {
    let s = raw.trim();
    if s.len() < 2 {
        return None;
    }
    let unit = s.as_bytes()[s.len() - 1];
    let val: u64 = s[..s.len() - 1].parse().ok()?;
    let ms = match unit {
        b'H' => val.saturating_mul(3_600_000),
        b'M' => val.saturating_mul(60_000),
        b'S' => val.saturating_mul(1_000),
        b'm' => val,
        b'u' => val.div_ceil(1_000),
        b'n' => val.div_ceil(1_000_000),
        _ => return None,
    };
    Some(ms.max(1))
}

/// Format milliseconds into a spec-compliant `grpc-timeout` header value (<= 8 digits).
pub fn format_grpc_timeout(ms: u64) -> String {
    const MAX_8_DIGITS: u64 = 99_999_999;
    let clamped = ms.max(1);
    if clamped <= MAX_8_DIGITS {
        return format!("{clamped}m");
    }
    let secs = clamped.div_ceil(1_000);
    if secs <= MAX_8_DIGITS {
        return format!("{secs}S");
    }
    let mins = clamped.div_ceil(60_000);
    if mins <= MAX_8_DIGITS {
        return format!("{mins}M");
    }
    let hours = clamped.div_ceil(3_600_000).min(MAX_8_DIGITS);
    format!("{hours}H")
}

/// Lightweight Protobuf wire-tag scanner to classify continuous high-rate setpoint/audio frames
/// (`TeleopRequest.velocity` field 4; `ExternalControlRequest.frame` field 7;
/// `VoiceAudioFrame.data` field 6) separately from reliable lifecycle transitions
/// (`Input`/`Claim`/`Hold`/`Close`/`Enter`/`Enable`/`Heartbeat`/`Disable` or
/// `VoiceAudioFrame.mode` / `end_of_utterance`).
pub fn is_high_rate_bidi_setpoint(channel: &str, raw_proto: &[u8]) -> bool {
    let (setpoint_field, lifecycle_fields): (u32, &[u32]) = match channel {
        "motion/teleop" => (4, &[3, 5, 6, 8]),
        "motion/external" => (7, &[4, 5, 6, 8, 9]),
        "voice/audio" => (6, &[7, 8]),
        _ => return false,
    };

    let mut pos = 0usize;
    let mut saw_setpoint = false;
    while pos < raw_proto.len() {
        let Some((tag, next)) = read_varint(raw_proto, pos) else {
            return false;
        };
        pos = next;
        let field_num = (tag >> 3) as u32;
        let wire_type = (tag & 0x07) as u8;
        if field_num == 0 {
            return false;
        }
        if lifecycle_fields.contains(&field_num) {
            return false;
        }
        if field_num == setpoint_field {
            saw_setpoint = true;
        }
        match wire_type {
            0 => {
                let Some((_, n)) = read_varint(raw_proto, pos) else {
                    return false;
                };
                pos = n;
            }
            1 => {
                let Some(n) = pos.checked_add(8) else {
                    return false;
                };
                if n > raw_proto.len() {
                    return false;
                }
                pos = n;
            }
            2 => {
                let Some((len, n)) = read_varint(raw_proto, pos) else {
                    return false;
                };
                let Ok(len_usize) = usize::try_from(len) else {
                    return false;
                };
                let Some(end) = n.checked_add(len_usize) else {
                    return false;
                };
                if end > raw_proto.len() {
                    return false;
                }
                pos = end;
            }
            5 => {
                let Some(n) = pos.checked_add(4) else {
                    return false;
                };
                if n > raw_proto.len() {
                    return false;
                }
                pos = n;
            }
            _ => return false,
        }
    }
    saw_setpoint
}

fn read_varint(buf: &[u8], mut pos: usize) -> Option<(u64, usize)> {
    let mut val = 0u64;
    let mut shift = 0u32;
    while pos < buf.len() {
        let b = buf[pos];
        pos += 1;
        val |= u64::from(b & 0x7f) << shift;
        if b & 0x80 == 0 {
            return Some((val, pos));
        }
        shift += 7;
        if shift >= 64 {
            return None;
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grpc_frame_and_attachment_roundtrip() {
        let raw = b"hello-proto";
        let framed = encode_grpc_frame(raw);
        assert_eq!(decode_single_grpc_frame(&framed).unwrap(), raw);

        let att = encode_attachment(&[
            (ATTACH_GRPC_PATH, "/doso.v1.Motion/StandUp"),
            (ATTACH_API_KEY, "secret"),
            (ATTACH_AUTHORIZATION, "Bearer viewer-token"),
        ]);
        let decoded = decode_attachment(&att);
        assert_eq!(
            decoded.get(ATTACH_GRPC_PATH).map(String::as_str),
            Some("/doso.v1.Motion/StandUp")
        );
        assert_eq!(
            decoded.get(ATTACH_API_KEY).map(String::as_str),
            Some("secret")
        );
        assert_eq!(
            decoded.get(ATTACH_AUTHORIZATION).map(String::as_str),
            Some("Bearer viewer-token")
        );

        let mut err = Status::failed_precondition("must be standing");
        err.metadata_mut().insert_bin(
            "doso-error-bin",
            tonic::metadata::MetadataValue::from_bytes(b"\x08\x01detail"),
        );
        let enc = encode_status_error(&err);
        assert!(enc.starts_with(STATUS_ERROR_MAGIC));
        let dec = decode_status_error(&enc);
        assert_eq!(dec.code(), tonic::Code::FailedPrecondition);
        assert_eq!(dec.message(), "must be standing");
        assert_eq!(
            dec.metadata()
                .get_bin("doso-error-bin")
                .unwrap()
                .to_bytes()
                .unwrap()
                .as_ref(),
            b"\x08\x01detail"
        );
    }

    #[test]
    fn zenoh_timeout_string_maps_to_deadline_exceeded() {
        let status = decode_status_error(b"Timeout");
        assert_eq!(status.code(), tonic::Code::DeadlineExceeded);
        assert!(status.message().contains("timed out"));
    }

    #[test]
    fn handles_large_attachment_and_large_utf8_status_without_wrap_or_split() {
        // > 64 KiB value would have wrapped with u16 lengths
        let big_val = "x".repeat(70_000);
        let att = encode_attachment(&[("big", &big_val), ("after", "ok")]);
        let decoded = decode_attachment(&att);
        assert_eq!(decoded.get("big").map(String::len), Some(70_000));
        assert_eq!(decoded.get("after").map(String::as_str), Some("ok"));

        // Multi-byte UTF-8 status > 64 KiB preserves valid UTF-8 and detail payload
        let utf8_msg = "机器人".repeat(25_000); // 225,000 bytes (> 64 KiB)
        let mut status = Status::failed_precondition(utf8_msg.clone());
        let big_detail = vec![0xAB; 70_000];
        status.metadata_mut().insert_bin(
            "doso-error-bin",
            tonic::metadata::MetadataValue::from_bytes(&big_detail),
        );
        let enc = encode_status_error(&status);
        let dec = decode_status_error(&enc);
        assert_eq!(dec.code(), tonic::Code::FailedPrecondition);
        assert_eq!(dec.message(), utf8_msg);
        assert_eq!(
            dec.metadata()
                .get_bin("doso-error-bin")
                .unwrap()
                .to_bytes()
                .unwrap()
                .len(),
            70_000
        );

        // Truncate multi-byte UTF-8 safely without panicking or producing invalid UTF-8
        assert_eq!(truncate_utf8("机器人", 4), "机");
        assert_eq!(truncate_utf8("机器人", 2), "");
    }

    #[test]
    fn format_grpc_timeout_never_exceeds_8_digits() {
        assert_eq!(format_grpc_timeout(0), "1m");
        assert_eq!(format_grpc_timeout(10_000), "10000m");
        assert_eq!(format_grpc_timeout(99_999_999), "99999999m");
        assert_eq!(format_grpc_timeout(100_000_000), "100000S");
        assert_eq!(format_grpc_timeout(u64::MAX), "99999999H");
    }

    #[test]
    fn classifies_bidi_setpoint_vs_lifecycle_frames() {
        // TeleopRequest { velocity (field 4, wire 2, len 0) } => 0x22, 0x00
        assert!(is_high_rate_bidi_setpoint("motion/teleop", &[0x22, 0x00]));
        // TeleopRequest { close (field 6, wire 2, len 0) } => 0x32, 0x00
        assert!(!is_high_rate_bidi_setpoint("motion/teleop", &[0x32, 0x00]));
        // ExternalControlRequest { frame (field 7, wire 2, len 0) } => 0x3a, 0x00
        assert!(is_high_rate_bidi_setpoint("motion/external", &[0x3a, 0x00]));
        // ExternalControlRequest { disable (field 9, wire 2, len 0) } => 0x4a, 0x00
        assert!(!is_high_rate_bidi_setpoint(
            "motion/external",
            &[0x4a, 0x00]
        ));
    }
}
