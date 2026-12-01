//! `Noise_IK_25519_ChaChaPoly_BLAKE2s`, as the secure channel uses it (docs/secure-channel.md
//! in the contracts): the IK handshake with empty payloads, then two cipher states with
//! explicit nonces. Written from the Noise specification (revision 34) on `x25519-dalek`,
//! `chacha20poly1305` and `blake2`, and checked against the contracts' test vectors.
//!
//! The device is the responder. The initiator is here for the tests (behind `test-utils`),
//! the app has its own.

use alloc::vec::Vec;

use blake2::{Blake2s256, Digest};
use chacha20poly1305::aead::{Aead, AeadInPlace, KeyInit, Payload};
use chacha20poly1305::{ChaCha20Poly1305, Key, Nonce};
use x25519_dalek::{PublicKey, StaticSecret};
use zeroize::Zeroize;

pub(crate) const PROTOCOL_NAME: &[u8] = b"Noise_IK_25519_ChaChaPoly_BLAKE2s";
pub(crate) const DH_LEN: usize = 32;
pub(crate) const TAG_LEN: usize = 16;
const HASH_LEN: usize = 32;
const BLOCK_LEN: usize = 64;

/// Length of handshake message 1 (e, encrypted s, the empty payload's tag).
pub(crate) const MESSAGE1_LEN: usize = DH_LEN + DH_LEN + TAG_LEN + TAG_LEN;
/// Length of handshake message 2 (e, the empty payload's tag).
pub(crate) const MESSAGE2_LEN: usize = DH_LEN + TAG_LEN;

/// A handshake or decryption failed. Deliberately says nothing more.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NoiseError;

fn hash(parts: &[&[u8]]) -> [u8; HASH_LEN] {
    let mut h = Blake2s256::new();
    for p in parts {
        h.update(p);
    }
    h.finalize().into()
}

fn hmac(key: &[u8; HASH_LEN], parts: &[&[u8]]) -> [u8; HASH_LEN] {
    let mut ipad = [0x36u8; BLOCK_LEN];
    let mut opad = [0x5cu8; BLOCK_LEN];
    for (i, k) in key.iter().enumerate() {
        ipad[i] ^= k;
        opad[i] ^= k;
    }
    let mut inner = Blake2s256::new();
    inner.update(ipad);
    for p in parts {
        inner.update(p);
    }
    let inner: [u8; HASH_LEN] = inner.finalize().into();
    let out = hash(&[&opad, &inner]);
    ipad.zeroize();
    opad.zeroize();
    out
}

/// HKDF with two outputs, as Noise defines it.
fn hkdf2(ck: &[u8; HASH_LEN], ikm: &[u8]) -> ([u8; HASH_LEN], [u8; HASH_LEN]) {
    let mut temp = hmac(ck, &[ikm]);
    let out1 = hmac(&temp, &[&[1]]);
    let out2 = hmac(&temp, &[&out1, &[2]]);
    temp.zeroize();
    (out1, out2)
}

fn nonce(n: u64) -> Nonce {
    let mut bytes = [0u8; 12];
    bytes[4..].copy_from_slice(&n.to_le_bytes());
    bytes.into()
}

/// A cipher state: a key and, for the handshake, its own nonce. Transport messages pass
/// their nonce explicitly (the frame's counter).
pub(crate) struct CipherState {
    cipher: ChaCha20Poly1305,
}

impl CipherState {
    fn new(key: &[u8; HASH_LEN]) -> Self {
        Self {
            cipher: ChaCha20Poly1305::new(Key::from_slice(key)),
        }
    }

    /// Encrypts `plaintext` with nonce `n` and empty associated data.
    #[cfg_attr(not(any(test, feature = "test-utils")), allow(dead_code))]
    pub(crate) fn encrypt(&self, n: u64, plaintext: &[u8]) -> Vec<u8> {
        self.encrypt_with_ad(n, &[], plaintext)
    }

    /// Decrypts `ciphertext` with nonce `n` and empty associated data.
    #[cfg_attr(not(any(test, feature = "test-utils")), allow(dead_code))]
    pub(crate) fn decrypt(&self, n: u64, ciphertext: &[u8]) -> Result<Vec<u8>, NoiseError> {
        self.decrypt_with_ad(n, &[], ciphertext)
    }

    /// Encrypts `buffer` in place with nonce `n` and empty associated data, and returns the
    /// tag: one buffer for the whole frame, which matters on the ESP's small heap.
    pub(crate) fn encrypt_in_place(&self, n: u64, buffer: &mut [u8]) -> [u8; TAG_LEN] {
        self.cipher
            .encrypt_in_place_detached(&nonce(n), &[], buffer)
            .map(Into::into)
            // Only fails for inputs far over any frame's size.
            .unwrap_or_default()
    }

    /// Decrypts `ciphertext` (with its tag) into a single new buffer.
    pub(crate) fn decrypt_into_vec(
        &self,
        n: u64,
        ciphertext: &[u8],
    ) -> Result<Vec<u8>, NoiseError> {
        let len = ciphertext.len().checked_sub(TAG_LEN).ok_or(NoiseError)?;
        let mut out = ciphertext[..len].to_vec();
        let tag = chacha20poly1305::Tag::from_slice(&ciphertext[len..]);
        self.cipher
            .decrypt_in_place_detached(&nonce(n), &[], &mut out, tag)
            .map_err(|_| NoiseError)?;
        Ok(out)
    }

    fn encrypt_with_ad(&self, n: u64, ad: &[u8], plaintext: &[u8]) -> Vec<u8> {
        self.cipher
            .encrypt(
                &nonce(n),
                Payload {
                    msg: plaintext,
                    aad: ad,
                },
            )
            // Only fails for inputs far over any frame's size.
            .unwrap_or_default()
    }

    fn decrypt_with_ad(&self, n: u64, ad: &[u8], ciphertext: &[u8]) -> Result<Vec<u8>, NoiseError> {
        self.cipher
            .decrypt(
                &nonce(n),
                Payload {
                    msg: ciphertext,
                    aad: ad,
                },
            )
            .map_err(|_| NoiseError)
    }
}

/// The symmetric state of a handshake.
struct SymmetricState {
    ck: [u8; HASH_LEN],
    h: [u8; HASH_LEN],
    k: Option<(CipherState, u64)>,
}

impl Drop for SymmetricState {
    fn drop(&mut self) {
        self.ck.zeroize();
    }
}

impl SymmetricState {
    fn new(prologue: &[u8]) -> Self {
        // The protocol name is longer than HASHLEN, so h starts as its hash.
        let h = hash(&[PROTOCOL_NAME]);
        let mut s = Self { ck: h, h, k: None };
        s.mix_hash(prologue);
        s
    }

    fn mix_hash(&mut self, data: &[u8]) {
        self.h = hash(&[&self.h, data]);
    }

    fn mix_key(&mut self, ikm: &[u8]) {
        let (ck, mut k) = hkdf2(&self.ck, ikm);
        self.ck = ck;
        self.k = Some((CipherState::new(&k), 0));
        k.zeroize();
    }

    fn encrypt_and_hash(&mut self, plaintext: &[u8]) -> Vec<u8> {
        let out = match self.k.as_mut() {
            Some((cipher, n)) => {
                let out = cipher.encrypt_with_ad(*n, &self.h, plaintext);
                *n += 1;
                out
            }
            None => plaintext.to_vec(),
        };
        self.mix_hash(&out);
        out
    }

    fn decrypt_and_hash(&mut self, ciphertext: &[u8]) -> Result<Vec<u8>, NoiseError> {
        let out = match self.k.as_mut() {
            Some((cipher, n)) => {
                let out = cipher.decrypt_with_ad(*n, &self.h, ciphertext)?;
                *n += 1;
                out
            }
            None => ciphertext.to_vec(),
        };
        self.mix_hash(ciphertext);
        Ok(out)
    }

    /// The two transport cipher states: initiator → responder, responder → initiator.
    fn split(&self) -> (CipherState, CipherState) {
        let (mut k1, mut k2) = hkdf2(&self.ck, &[]);
        let out = (CipherState::new(&k1), CipherState::new(&k2));
        k1.zeroize();
        k2.zeroize();
        out
    }
}

fn dh(secret: &StaticSecret, public: &[u8; DH_LEN]) -> Result<[u8; DH_LEN], NoiseError> {
    let shared = secret.diffie_hellman(&PublicKey::from(*public));
    // A low-order point gives an all-zero output: refuse it rather than key on it.
    if !shared.was_contributory() {
        return Err(NoiseError);
    }
    Ok(*shared.as_bytes())
}

/// A finished handshake, on the device's side.
pub(crate) struct ResponderResult {
    /// The client's static public key, learned from message 1.
    pub(crate) client_static: [u8; DH_LEN],
    /// The client's ephemeral public key, to refuse a replayed message 1.
    pub(crate) client_ephemeral: [u8; DH_LEN],
    /// Message 2, to send back.
    pub(crate) message2: Vec<u8>,
    /// Decrypts client → device.
    pub(crate) receive: CipherState,
    /// Encrypts device → client.
    pub(crate) send: CipherState,
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) handshake_hash: [u8; HASH_LEN],
}

/// Reads message 1 and writes message 2, as the responder. `accept` sees the client's
/// static key once message 1 is authenticated, and refuses the handshake by returning
/// `false` (an unknown key): message 2 is then never computed.
pub(crate) fn respond(
    prologue: &[u8],
    device_static: &StaticSecret,
    device_ephemeral: &StaticSecret,
    message1: &[u8],
    accept: impl FnOnce(&[u8; DH_LEN]) -> bool,
) -> Result<ResponderResult, NoiseError> {
    if message1.len() != MESSAGE1_LEN {
        return Err(NoiseError);
    }
    let device_public = PublicKey::from(device_static);
    let mut s = SymmetricState::new(prologue);
    // Pre-message: <- s
    s.mix_hash(device_public.as_bytes());
    // -> e
    let re: [u8; DH_LEN] = message1[..DH_LEN].try_into().map_err(|_| NoiseError)?;
    s.mix_hash(&re);
    // es
    s.mix_key(&dh(device_static, &re)?);
    // s
    let rs: [u8; DH_LEN] = s
        .decrypt_and_hash(&message1[DH_LEN..DH_LEN * 2 + TAG_LEN])?
        .try_into()
        .map_err(|_| NoiseError)?;
    // ss
    s.mix_key(&dh(device_static, &rs)?);
    // payload (empty)
    if !s
        .decrypt_and_hash(&message1[DH_LEN * 2 + TAG_LEN..])?
        .is_empty()
    {
        return Err(NoiseError);
    }
    if !accept(&rs) {
        return Err(NoiseError);
    }
    // <- e
    let e_public = PublicKey::from(device_ephemeral);
    let mut message2 = Vec::with_capacity(MESSAGE2_LEN);
    message2.extend_from_slice(e_public.as_bytes());
    s.mix_hash(e_public.as_bytes());
    // ee
    s.mix_key(&dh(device_ephemeral, &re)?);
    // se
    s.mix_key(&dh(device_ephemeral, &rs)?);
    // payload (empty)
    message2.extend_from_slice(&s.encrypt_and_hash(&[]));
    let (receive, send) = s.split();
    Ok(ResponderResult {
        client_static: rs,
        client_ephemeral: re,
        message2,
        receive,
        send,
        handshake_hash: s.h,
    })
}

/// The client side of the handshake. For tests only: the app has its own.
#[cfg(any(test, feature = "test-utils"))]
pub mod initiator {
    use super::*;

    /// A client between message 1 and message 2.
    pub struct Initiator {
        s: SymmetricState,
        e: StaticSecret,
        client_static: StaticSecret,
        device_static: [u8; DH_LEN],
    }

    /// The client's two transport cipher states.
    pub struct InitiatorSession {
        pub(crate) send: CipherState,
        pub(crate) receive: CipherState,
        pub handshake_hash: [u8; HASH_LEN],
    }

    impl InitiatorSession {
        /// Encrypts client → device with nonce `n`.
        pub fn encrypt(&self, n: u64, plaintext: &[u8]) -> Vec<u8> {
            self.send.encrypt(n, plaintext)
        }

        /// Decrypts device → client with nonce `n`.
        pub fn decrypt(&self, n: u64, ciphertext: &[u8]) -> Result<Vec<u8>, NoiseError> {
            self.receive.decrypt(n, ciphertext)
        }
    }

    impl Initiator {
        /// Writes message 1.
        pub fn start(
            prologue: &[u8],
            client_static: [u8; 32],
            client_ephemeral: [u8; 32],
            device_static: [u8; DH_LEN],
        ) -> Result<(Self, Vec<u8>), NoiseError> {
            let client_static = StaticSecret::from(client_static);
            let e = StaticSecret::from(client_ephemeral);
            let mut s = SymmetricState::new(prologue);
            s.mix_hash(&device_static);
            let e_public = PublicKey::from(&e);
            let mut message1 = Vec::with_capacity(MESSAGE1_LEN);
            message1.extend_from_slice(e_public.as_bytes());
            s.mix_hash(e_public.as_bytes());
            s.mix_key(&dh(&e, &device_static)?);
            let s_public = PublicKey::from(&client_static);
            message1.extend_from_slice(&s.encrypt_and_hash(s_public.as_bytes()));
            s.mix_key(&dh(&client_static, &device_static)?);
            message1.extend_from_slice(&s.encrypt_and_hash(&[]));
            Ok((
                Self {
                    s,
                    e,
                    client_static,
                    device_static,
                },
                message1,
            ))
        }

        /// Reads message 2.
        pub fn finish(mut self, message2: &[u8]) -> Result<InitiatorSession, NoiseError> {
            let _ = self.device_static;
            if message2.len() != MESSAGE2_LEN {
                return Err(NoiseError);
            }
            let re: [u8; DH_LEN] = message2[..DH_LEN].try_into().map_err(|_| NoiseError)?;
            self.s.mix_hash(&re);
            self.s.mix_key(&dh(&self.e, &re)?);
            self.s.mix_key(&dh(&self.client_static, &re)?);
            if !self.s.decrypt_and_hash(&message2[DH_LEN..])?.is_empty() {
                return Err(NoiseError);
            }
            let (send, receive) = self.s.split();
            Ok(InitiatorSession {
                send,
                receive,
                handshake_hash: self.s.h,
            })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::initiator::Initiator;
    use super::*;

    fn vectors() -> serde_json::Value {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../contracts/docs/secure-channel-vectors.json"
        );
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
    }

    fn hex(v: &serde_json::Value) -> Vec<u8> {
        let s = v.as_str().unwrap();
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    fn key(v: &serde_json::Value) -> [u8; 32] {
        hex(v).try_into().unwrap()
    }

    /// Both sides of the handshake and every transport frame of the contracts' vectors,
    /// byte for byte.
    #[test]
    fn matches_the_contract_vectors() {
        let v = vectors();
        assert_eq!(v["protocol"].as_str().unwrap().as_bytes(), PROTOCOL_NAME);
        let prologue = hex(&v["prologue"]);
        let session_id = hex(&v["session_id"]);
        let init_frame = hex(&v["handshake_init_frame"]);
        let response_frame = hex(&v["handshake_response_frame"]);
        assert_eq!(init_frame[0], 1);
        assert_eq!(&init_frame[1..5], session_id.as_slice());
        assert_eq!(response_frame[0], 2);

        // The client's side.
        let (initiator, message1) = Initiator::start(
            &prologue,
            key(&v["client_static_private"]),
            key(&v["client_ephemeral_private"]),
            key(&v["device_static_public"]),
        )
        .unwrap();
        assert_eq!(message1, init_frame[5..]);

        // The device's side.
        let device_static = StaticSecret::from(key(&v["device_static_private"]));
        let device_ephemeral = StaticSecret::from(key(&v["device_ephemeral_private"]));
        let mut seen = None;
        let device = respond(
            &prologue,
            &device_static,
            &device_ephemeral,
            &message1,
            |k| {
                seen = Some(*k);
                true
            },
        )
        .unwrap();
        assert_eq!(seen, Some(key(&v["client_static_public"])));
        assert_eq!(device.client_static, key(&v["client_static_public"]));
        assert_eq!(device.message2, response_frame[5..]);
        assert_eq!(device.handshake_hash.to_vec(), hex(&v["handshake_hash"]));

        let client = initiator.finish(&device.message2).unwrap();
        assert_eq!(client.handshake_hash.to_vec(), hex(&v["handshake_hash"]));

        for f in v["client_to_device"].as_array().unwrap() {
            let counter = f["counter"].as_u64().unwrap();
            let plaintext = hex(&f["plaintext"]);
            let frame = hex(&f["frame"]);
            assert_eq!(frame[0], 3);
            assert_eq!(frame[5..13], counter.to_be_bytes());
            assert_eq!(client.encrypt(counter, &plaintext), frame[13..]);
            assert_eq!(
                device.receive.decrypt(counter, &frame[13..]).unwrap(),
                plaintext
            );
        }
        for f in v["device_to_client"].as_array().unwrap() {
            let counter = f["counter"].as_u64().unwrap();
            let plaintext = hex(&f["plaintext"]);
            let frame = hex(&f["frame"]);
            assert_eq!(device.send.encrypt(counter, &plaintext), frame[13..]);
            assert_eq!(client.decrypt(counter, &frame[13..]).unwrap(), plaintext);
        }
    }

    #[test]
    fn a_wrong_prologue_or_device_key_fails_the_handshake() {
        let v = vectors();
        let prologue = hex(&v["prologue"]);
        let message1 = &hex(&v["handshake_init_frame"])[5..];
        let device_static = StaticSecret::from(key(&v["device_static_private"]));
        let ephemeral = StaticSecret::from(key(&v["device_ephemeral_private"]));
        assert!(
            respond(
                b"opencar/secure/2",
                &device_static,
                &ephemeral,
                message1,
                |_| true
            )
            .is_err()
        );
        let other = StaticSecret::from([7u8; 32]);
        assert!(respond(&prologue, &other, &ephemeral, message1, |_| true).is_err());
        // Refused by the registry: no message 2.
        assert!(respond(&prologue, &device_static, &ephemeral, message1, |_| false).is_err());
        let mut tampered = message1.to_vec();
        tampered[40] ^= 1;
        assert!(respond(&prologue, &device_static, &ephemeral, &tampered, |_| true).is_err());
    }
}
