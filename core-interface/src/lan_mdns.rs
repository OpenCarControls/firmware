//! A minimal mDNS responder for the one LAN service (docs/lan.md, RFC 6762 and 6763), for
//! boards without an mDNS library: it builds the answers, the board owns the UDP socket on
//! [`LAN_MDNS_PORT`] in the [`LAN_MDNS_GROUP`].
//!
//! It answers questions for the service's PTR, the instance's SRV and TXT, and the host's
//! A record, always with all four records, so one answer is enough to connect. A query
//! from a port other than 5353 is a one-shot "legacy unicast" query (what the app sends):
//! the answer goes back to it by unicast, with its ID and questions and short TTLs.

use alloc::format;
use alloc::string::String;
use alloc::vec::Vec;

use crate::lan::{LAN_MDNS_SERVICE, lan_mdns_txt};

/// The mDNS UDP port.
pub const LAN_MDNS_PORT: u16 = 5353;
/// The mDNS IPv4 multicast group.
pub const LAN_MDNS_GROUP: [u8; 4] = [224, 0, 0, 251];

const TYPE_A: u16 = 1;
const TYPE_PTR: u16 = 12;
const TYPE_TXT: u16 = 16;
const TYPE_SRV: u16 = 33;
const TYPE_ANY: u16 = 255;
const CLASS_IN: u16 = 1;
/// The cache-flush bit of a unique record's class in a multicast answer.
const CACHE_FLUSH: u16 = 0x8000;
/// TTL of multicast answers, in seconds (RFC 6762 recommends 120 s for host records).
const TTL: u32 = 120;
/// TTL of legacy unicast answers: at most 10 s (RFC 6762, section 6.7).
const LEGACY_TTL: u32 = 10;
/// Longest DNS label.
const MAX_LABEL: usize = 63;

/// The names the device answers for.
struct Names {
    service: String,
    instance: String,
    host: String,
}

fn names(instance_name: &str, key_id: &str) -> Names {
    let service = format!("{LAN_MDNS_SERVICE}.local");
    // Two devices with the same name stay apart by their key IDs.
    let short_id: String = key_id.chars().take(4).collect();
    let mut instance_label: String = format!("{instance_name}-{short_id}")
        .chars()
        .map(|c| if c == '.' { '-' } else { c })
        .collect();
    while instance_label.len() > MAX_LABEL {
        instance_label.pop();
    }
    let instance = format!("{instance_label}.{service}");
    let host = format!("opencar-{key_id}.local");
    Names {
        service,
        instance,
        host,
    }
}

/// The reply to the mDNS `query`, from a querier on port 5353 (`legacy_unicast` false) or
/// another port (true), for a device named `instance_name` at `ipv4`, listening on TCP
/// `port`. `None` to stay silent: not a query, nothing asked about this device, or no
/// identity yet.
pub fn lan_mdns_response(
    query: &[u8],
    legacy_unicast: bool,
    instance_name: &str,
    ipv4: [u8; 4],
    port: u16,
) -> Option<Vec<u8>> {
    let txt = lan_mdns_txt()?;
    let names = names(instance_name, &txt[0].1);
    if query.len() < 12 {
        return None;
    }
    let flags = u16::from_be_bytes([query[2], query[3]]);
    // A response, or another opcode than a standard query.
    if flags & 0x8000 != 0 || (flags >> 11) & 0xF != 0 {
        return None;
    }
    let questions = u16::from_be_bytes([query[4], query[5]]);
    let mut offset = 12;
    let mut asked = false;
    for _ in 0..questions {
        let (name, after) = read_name(query, offset)?;
        if query.len() < after + 4 {
            return None;
        }
        let qtype = u16::from_be_bytes([query[after], query[after + 1]]);
        offset = after + 4;
        let is = |n: &str| name.eq_ignore_ascii_case(n);
        asked |= (is(&names.service) && matches!(qtype, TYPE_PTR | TYPE_ANY))
            || (is(&names.instance) && matches!(qtype, TYPE_SRV | TYPE_TXT | TYPE_ANY))
            || (is(&names.host) && matches!(qtype, TYPE_A | TYPE_ANY));
    }
    if !asked {
        return None;
    }
    let mut out = Vec::with_capacity(256);
    let id = if legacy_unicast {
        [query[0], query[1]]
    } else {
        [0, 0]
    };
    let echoed = if legacy_unicast { questions } else { 0 };
    header(&mut out, id, echoed);
    if legacy_unicast {
        out.extend_from_slice(&query[12..offset]);
    }
    records(&mut out, &names, &txt, ipv4, port, legacy_unicast);
    Some(out)
}

/// An unsolicited announcement of the device (RFC 6762, section 8.3), sent to the group
/// when its address is new. `None` without an identity.
pub fn lan_mdns_announcement(instance_name: &str, ipv4: [u8; 4], port: u16) -> Option<Vec<u8>> {
    let txt = lan_mdns_txt()?;
    let names = names(instance_name, &txt[0].1);
    let mut out = Vec::with_capacity(256);
    header(&mut out, [0, 0], 0);
    records(&mut out, &names, &txt, ipv4, port, false);
    Some(out)
}

fn header(out: &mut Vec<u8>, id: [u8; 2], questions: u16) {
    out.extend_from_slice(&id);
    // A response, authoritative.
    out.extend_from_slice(&0x8400u16.to_be_bytes());
    out.extend_from_slice(&questions.to_be_bytes());
    // Four answers, no authority or additional records.
    out.extend_from_slice(&4u16.to_be_bytes());
    out.extend_from_slice(&[0, 0, 0, 0]);
}

fn records(
    out: &mut Vec<u8>,
    names: &Names,
    txt: &[(&'static str, String); 2],
    ipv4: [u8; 4],
    port: u16,
    legacy_unicast: bool,
) {
    let ttl = if legacy_unicast { LEGACY_TTL } else { TTL };
    // Unique records flush caches, except in legacy unicast answers.
    let unique = if legacy_unicast {
        CLASS_IN
    } else {
        CLASS_IN | CACHE_FLUSH
    };

    let mut ptr = Vec::new();
    write_name(&mut ptr, &names.instance);
    record(out, &names.service, TYPE_PTR, CLASS_IN, ttl, &ptr);

    let mut srv = Vec::new();
    srv.extend_from_slice(&[0, 0, 0, 0]);
    srv.extend_from_slice(&port.to_be_bytes());
    write_name(&mut srv, &names.host);
    record(out, &names.instance, TYPE_SRV, unique, ttl, &srv);

    let mut text = Vec::new();
    for (key, value) in txt {
        let entry = format!("{key}={value}");
        text.push(entry.len().min(255) as u8);
        text.extend_from_slice(&entry.as_bytes()[..entry.len().min(255)]);
    }
    record(out, &names.instance, TYPE_TXT, unique, ttl, &text);

    record(out, &names.host, TYPE_A, unique, ttl, &ipv4);
}

fn record(out: &mut Vec<u8>, name: &str, rtype: u16, class: u16, ttl: u32, data: &[u8]) {
    write_name(out, name);
    out.extend_from_slice(&rtype.to_be_bytes());
    out.extend_from_slice(&class.to_be_bytes());
    out.extend_from_slice(&ttl.to_be_bytes());
    out.extend_from_slice(&(data.len() as u16).to_be_bytes());
    out.extend_from_slice(data);
}

/// `name` as length-prefixed labels and the closing zero. The instance label has no dots
/// (they are replaced), so splitting on them gives the labels.
fn write_name(out: &mut Vec<u8>, name: &str) {
    for label in name.split('.').filter(|l| !l.is_empty()) {
        let bytes = &label.as_bytes()[..label.len().min(MAX_LABEL)];
        out.push(bytes.len() as u8);
        out.extend_from_slice(bytes);
    }
    out.push(0);
}

/// The (possibly compressed) name at `offset`, with dots, and the offset after it. `None`
/// if it runs past the message or loops.
fn read_name(message: &[u8], offset: usize) -> Option<(String, usize)> {
    let mut name = String::new();
    let mut position = offset;
    let mut end = None;
    for _ in 0..64 {
        let length = *message.get(position)? as usize;
        if length == 0 {
            return Some((name, end.unwrap_or(position + 1)));
        }
        if length & 0xC0 == 0xC0 {
            let low = *message.get(position + 1)? as usize;
            end.get_or_insert(position + 2);
            position = ((length & 0x3F) << 8) | low;
            continue;
        }
        let label = message.get(position + 1..position + 1 + length)?;
        if !name.is_empty() {
            name.push('.');
        }
        name.push_str(&String::from_utf8_lossy(label));
        position += 1 + length;
    }
    None
}
