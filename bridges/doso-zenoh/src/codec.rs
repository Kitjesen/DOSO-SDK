//! Compact binary framing & metadata/error attachment codecs for DOSO Zenoh transport.
//!
//! Wire format on Zenoh is **pure Protobuf bytes** (`ZBytes`) with zero HTTP/2 headers.
//! Metadata (such as `x-api-key`, `grpc-path`, `doso-sid`, `doso-timeout-ms`) travels in
//! Zenoh's native `attachment` field as length-prefixed UTF-8 key-value pairs.

use std::collections::BTreeMap;

use anyhow::{bail, Result};
use bytes::{BufMut, Bytes, BytesMut};
use http_body_util::BodyExt;
use tonic::Status;

pub const ATTACH_GRPC_PATH: &str = "p";
pub const ATTACH_API_KEY: &str = "k";
pub const ATTACH_SESSION_ID: &str = "s";
pub const ATTACH_TIMEOUT_MS: &str = "t";
pub const ATTACH_STREAM_END: &str = "e";
pub const ATTACH_ERR_CODE: &str = "c";

/// Encode a single raw Protobuf payload into a 5-byte gRPC uncompressed frame (`[0, len_be_u32, bytes]`).
pub fn encode_grpc_frame(proto_bytes: &[u8]) -> Bytes {
    let mut buf = BytesMut::with_capacity(5 + proto_bytes.len());
    buf.put_u8(0);
    buf.put_u32(proto_bytes.len() as u32);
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
    if framed.len() < 5 + len {
        bail!(
            "truncated gRPC frame body: need {}, got {}",
            5 + len,
            framed.len()
        );
    }
    Ok(framed[5..5 + len].to_vec())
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
        if self.buf.len() < 5 + len {
            return Ok(None);
        }
        let frame = self.buf.split_to(5 + len);
        Ok(Some(frame[5..].to_vec()))
    }
}

/// Collect a `tonic::body::Body` completely and strip the 5-byte gRPC frame prefix -> raw Protobuf bytes.
pub async fn collect_unary_proto(body: tonic::body::Body) -> Result<Vec<u8>> {
    let collected = body
        .collect()
        .await
        .map_err(|e| anyhow::anyhow!("failed collecting request body: {e}"))?;
    decode_single_grpc_frame(&collected.to_bytes())
}

/// Encode key-value metadata pairs into compact length-prefixed binary bytes for Zenoh attachments.
pub fn encode_attachment(pairs: &[(&str, &str)]) -> Vec<u8> {
    let mut out = Vec::with_capacity(64);
    for (k, v) in pairs {
        if v.is_empty() {
            continue;
        }
        let kb = k.as_bytes();
        let vb = v.as_bytes();
        out.extend_from_slice(&(kb.len() as u16).to_le_bytes());
        out.extend_from_slice(kb);
        out.extend_from_slice(&(vb.len() as u16).to_le_bytes());
        out.extend_from_slice(vb);
    }
    out
}

/// Decode Zenoh attachment bytes back into string key-value map.
pub fn decode_attachment(bytes: &[u8]) -> BTreeMap<String, String> {
    let mut map = BTreeMap::new();
    let mut pos = 0usize;
    while pos + 2 <= bytes.len() {
        let klen = u16::from_le_bytes([bytes[pos], bytes[pos + 1]]) as usize;
        pos += 2;
        if pos + klen + 2 > bytes.len() {
            break;
        }
        let key = String::from_utf8_lossy(&bytes[pos..pos + klen]).into_owned();
        pos += klen;
        let vlen = u16::from_le_bytes([bytes[pos], bytes[pos + 1]]) as usize;
        pos += 2;
        if pos + vlen > bytes.len() {
            break;
        }
        let val = String::from_utf8_lossy(&bytes[pos..pos + vlen]).into_owned();
        pos += vlen;
        map.insert(key, val);
    }
    map
}

/// Encode a `tonic::Status` (including optional `doso-error-bin` binary detail) into
/// compact Zenoh error payload `[code_u8][msg_len_u16_le][msg_utf8][detail_len_u16_le][detail_bin]`.
pub fn encode_status_error(status: &Status) -> Vec<u8> {
    let msg = status.message().as_bytes();
    let msg_len = msg.len().min(u16::MAX as usize);
    let detail_bytes = status
        .metadata()
        .get_bin("doso-error-bin")
        .and_then(|v| v.to_bytes().ok());
    let detail_slice = detail_bytes.as_deref().unwrap_or(&[]);
    let detail_len = detail_slice.len().min(u16::MAX as usize);

    let mut out = Vec::with_capacity(1 + 2 + msg_len + 2 + detail_len);
    out.push(status.code() as u8);
    out.extend_from_slice(&(msg_len as u16).to_le_bytes());
    out.extend_from_slice(&msg[..msg_len]);
    out.extend_from_slice(&(detail_len as u16).to_le_bytes());
    out.extend_from_slice(&detail_slice[..detail_len]);
    out
}

/// Decode Zenoh error payload back into a `tonic::Status` (preserving `doso-error-bin` if present).
pub fn decode_status_error(bytes: &[u8]) -> Status {
    if bytes.is_empty() {
        return Status::unknown("empty zenoh error reply");
    }
    let code = tonic::Code::from_i32(i32::from(bytes[0]));
    if bytes.len() < 3 {
        return Status::new(code, String::from_utf8_lossy(&bytes[1..]).into_owned());
    }
    let msg_len = u16::from_le_bytes([bytes[1], bytes[2]]) as usize;
    if 3 + msg_len > bytes.len() {
        return Status::new(code, String::from_utf8_lossy(&bytes[1..]).into_owned());
    }
    let message = String::from_utf8_lossy(&bytes[3..3 + msg_len]).into_owned();
    let mut status = Status::new(code, message);
    let pos = 3 + msg_len;
    if pos + 2 <= bytes.len() {
        let detail_len = u16::from_le_bytes([bytes[pos], bytes[pos + 1]]) as usize;
        let dstart = pos + 2;
        if detail_len > 0 && dstart + detail_len <= bytes.len() {
            status.metadata_mut().insert_bin(
                "doso-error-bin",
                tonic::metadata::MetadataValue::from_bytes(&bytes[dstart..dstart + detail_len]),
            );
        }
    }
    status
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

        let mut err = Status::failed_precondition("must be standing");
        err.metadata_mut().insert_bin(
            "doso-error-bin",
            tonic::metadata::MetadataValue::from_bytes(b"\x08\x01detail"),
        );
        let enc = encode_status_error(&err);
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
}
