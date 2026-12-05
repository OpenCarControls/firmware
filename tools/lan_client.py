#!/usr/bin/env python3
"""A LAN direct test client for the PC firmware (docs/lan.md).

It plays the app's part on the LAN: finds the device with the UDP probe, connects over
TCP, runs the secure channel handshake (Noise IK) with an enrolled client key, prints
what the device sends, and sends a virtual-car door lock command.

Setup, once per device identity, goes through the PC board's BLE mock (HTTP): pair,
approve the car, unlock the dev lock (debug builds), validate the phone with the
virtual car's cluster code (read it from the firmware's log), and enroll the key. The
mock identifies the "phone" by the client's IP address.

    python3 -m venv .venv && .venv/bin/pip install noiseprotocol==0.3.1
    .venv/bin/python -I tools/lan_client.py setup              # once
    .venv/bin/python -I tools/lan_client.py discover
    .venv/bin/python -I tools/lan_client.py run [--host 127.0.0.1] [--lock | --unlock]

The client's key and the device's public key are kept in `.lan-client.json` (or
`--state`), which is gitignored.
"""

import argparse
import json
import os
import secrets
import socket
import struct
import sys
import time
import urllib.request

from noise.connection import Keypair, NoiseConnection

PROTOCOL = b"Noise_IK_25519_ChaChaPoly_BLAKE2s"
PROLOGUE_LABEL = b"opencar/secure/1"
TCP_PORT = 4734
UDP_PORT = 4735
PROBE_MAGIC = b"OCDQ"
REPLY_MAGIC = b"OCDR"
VERSION = 1
HANDSHAKE_TIMEOUT_S = 10

# ── Protobuf, by hand (only the fields this client needs) ───────────────────


def varint(n):
    out = bytearray()
    while True:
        b = n & 0x7F
        n >>= 7
        if n:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def field_varint(num, value):
    return varint(num << 3) + varint(value)


def field_bytes(num, value):
    return varint((num << 3) | 2) + varint(len(value)) + value


def parse(data):
    """Decodes one message into {field number: [values]} (bytes for length-delimited)."""
    fields, i = {}, 0
    while i < len(data):
        key, i = read_varint(data, i)
        num, wire = key >> 3, key & 7
        if wire == 0:
            value, i = read_varint(data, i)
        elif wire == 2:
            length, i = read_varint(data, i)
            value, i = data[i : i + length], i + length
        elif wire == 1:
            value, i = data[i : i + 8], i + 8
        elif wire == 5:
            value, i = data[i : i + 4], i + 4
        else:
            raise ValueError(f"wire type {wire}")
        fields.setdefault(num, []).append(value)
    return fields


def read_varint(data, i):
    shift = value = 0
    while True:
        b = data[i]
        i += 1
        value |= (b & 0x7F) << shift
        if not b & 0x80:
            return value, i
        shift += 7


def app_to_device(message_id, platform_id, payload_field, payload):
    return (
        field_varint(1, message_id)
        + field_varint(2, platform_id)
        + field_bytes(payload_field, payload)
    )


def system_command(platform_id, action_field, action):
    """AppToDevice.system_command (3) with SystemCommand.<action_field>."""
    return app_to_device(next_id(), platform_id, 3, field_bytes(action_field, action))


_next = int(time.time() * 1000)


def next_id():
    global _next
    _next += 1
    return _next


def describe(msg):
    """A one-line summary of a DeviceToApp."""
    d = parse(msg)
    if 4 in d:
        r = parse(d[4][0])
        ok = bool(r.get(2, [0])[0])
        err = r.get(3, [b""])[0].decode(errors="replace")
        return f"command response {r.get(1, [0])[0]}: {'ok' if ok else 'failed'} {err}".strip()
    if 3 in d:
        u = parse(d[3][0])
        parts = []
        if 1 in u:
            s = parse(u[1][0])
            if 6 in s:
                a = parse(s[6][0])
                parts.append(f"availability basic={len(a.get(1, []))} advanced={len(a.get(2, []))}")
            if 11 in s:
                parts.append(f"lan_address={s[11][0].decode()}")
            if 10 in s:
                parts.append("device_identity")
        if 2 in u:
            v = parse(u[2][0])
            parts.append(
                f"vehicle state basic={len(v.get(1, [b''])[0])}B advanced={len(v.get(2, [b''])[0])}B"
            )
        return "state update: " + ", ".join(parts)
    return f"message {sorted(d)}"


# ── Setup through the BLE mock ──────────────────────────────────────────────


def http(base, method, path, body=None):
    req = urllib.request.Request(base + path, data=body, method=method)
    with urllib.request.urlopen(req, timeout=5) as resp:
        return resp.status, resp.read()


def drain_mock(base, seconds=1.0):
    """Everything the mock's BLE side has queued, as DeviceToApp bytes."""
    out, end = [], time.time() + seconds
    while time.time() < end:
        status, body = http(base, "GET", "/state")
        if status == 200:
            out.append(body)
        else:
            time.sleep(0.1)
    return out


def setup(args):
    base = f"http://{args.mock}"
    state = load_state(args.state)
    private = bytes.fromhex(state["client_private"]) if "client_private" in state else secrets.token_bytes(32)
    public = public_key(private)

    msgs = drain_mock(base, 0.5)
    platform_id = next((parse(m)[2][0] for m in msgs if 2 in parse(m)), None)
    print("Opening the pairing window and pairing…")
    http(base, "POST", "/pairing")
    http(base, "POST", "/pair")
    if platform_id is None:
        msgs = drain_mock(base, 2)
        platform_id = next((parse(m)[2][0] for m in msgs if 2 in parse(m)), None)
    if platform_id is None:
        sys.exit("No message from the device: is the PC firmware running with the virtual car?")

    def send(cmd):
        http(base, "POST", "/cmd", cmd)
        return [describe(m) for m in drain_mock(base, 1)]

    print("Approving the car:", send(system_command(platform_id, 8, field_varint(1, 1))))
    print("Unlocking the dev lock:", send(system_command(platform_id, 9, field_varint(1, 1))))
    print("Starting validation:", send(system_command(platform_id, 11, field_bytes(1, b"virtual_car.cluster_code"))))
    code = input("Validation code from the firmware's log ('the cluster shows the validation code …'): ").strip()
    print("Submitting it:", send(system_command(platform_id, 12, field_bytes(1, code.encode()))))

    enroll = field_bytes(1, public) + field_varint(2, 1) + field_bytes(3, b"lan_client.py")
    http(base, "POST", "/cmd", system_command(platform_id, 14, enroll))
    identity = None
    for m in drain_mock(base, 2):
        d = parse(m)
        print("  ", describe(m))
        for found in find_identities(d):
            identity = found
    if identity is None:
        sys.exit("The device didn't report its identity: was the phone validated?")
    state.update(
        client_private=private.hex(),
        device_public=identity[0].hex(),
        device_key_id=identity[1],
        platform_id=platform_id,
    )
    save_state(args.state, state)
    print(f"Enrolled. Device key ID {identity[1]}; saved to {args.state}")


def find_identities(d):
    """DeviceIdentity (public key, key ID) in a DeviceToApp: in a system state or in a
    SystemCommandResult."""
    found = []
    if 3 in d:
        u = parse(d[3][0])
        if 1 in u:
            s = parse(u[1][0])
            if 10 in s:
                found.append(s[10][0])
    if 4 in d:
        r = parse(d[4][0])
        if 8 in r:
            result = parse(r[8][0])
            if 5 in result:
                found.append(result[5][0])
    out = []
    for raw in found:
        i = parse(raw)
        out.append((i[1][0], i[2][0].decode()))
    return out


def public_key(private):
    conn = NoiseConnection.from_name(PROTOCOL)
    conn.set_keypair_from_private_bytes(Keypair.STATIC, private)
    return conn.noise_protocol.keypairs["s"].public_bytes


def load_state(path):
    try:
        with open(path) as f:
            return json.load(f)
    except FileNotFoundError:
        return {}


def save_state(path, state):
    with open(path, "w") as f:
        json.dump(state, f, indent=2)
    os.chmod(path, 0o600)


# ── Discovery ───────────────────────────────────────────────────────────────


def probe(key_id_hex=None, target="255.255.255.255", timeout=1.0):
    key_id = bytes.fromhex(key_id_hex) if key_id_hex else bytes(10)
    packet = PROBE_MAGIC + bytes([VERSION]) + key_id
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.settimeout(0.2)
    found = {}
    for _ in range(3):
        sock.sendto(packet, (target, UDP_PORT))
        end = time.time() + 0.5
        while time.time() < end:
            try:
                data, (host, _) = sock.recvfrom(64)
            except socket.timeout:
                continue
            if len(data) == 17 and data[:4] == REPLY_MAGIC and data[4] == VERSION:
                found[data[5:15].hex()] = (host, struct.unpack(">H", data[15:17])[0])
    time.sleep(timeout)
    return found


def discover(args):
    found = probe(target=args.target)
    if not found:
        print("No device answered (client isolation, or the firmware isn't running with LAN).")
    for key_id, (host, port) in found.items():
        print(f"{key_id} at {host}:{port}")


# ── The channel ─────────────────────────────────────────────────────────────


class Channel:
    def __init__(self, sock, conn, session_id):
        self.sock, self.conn, self.session_id = sock, conn, session_id
        self.counter = 0
        self.buf = b""

    def send(self, plaintext):
        ct = self.conn.encrypt(plaintext)
        frame = b"\x03" + self.session_id + struct.pack(">Q", self.counter) + ct
        self.counter += 1
        self.sock.sendall(struct.pack(">H", len(frame)) + frame)

    def receive(self, timeout):
        """The next frame's plaintext, or None after `timeout` seconds."""
        self.sock.settimeout(timeout)
        while True:
            if len(self.buf) >= 2:
                length = struct.unpack(">H", self.buf[:2])[0]
                if len(self.buf) >= 2 + length:
                    frame, self.buf = self.buf[2 : 2 + length], self.buf[2 + length :]
                    if frame[0] == 5:
                        raise RuntimeError("unknown session: the device restarted")
                    return self.conn.decrypt(frame[13:])
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                return None
            if not chunk:
                raise RuntimeError("the device closed the connection")
            self.buf += chunk


def connect(host, port, state):
    sock = socket.create_connection((host, port), timeout=3)
    conn = NoiseConnection.from_name(PROTOCOL)
    conn.set_as_initiator()
    conn.set_keypair_from_private_bytes(Keypair.STATIC, bytes.fromhex(state["client_private"]))
    conn.set_keypair_from_public_bytes(Keypair.REMOTE_STATIC, bytes.fromhex(state["device_public"]))
    conn.set_prologue(PROLOGUE_LABEL + b"\x00" + state["device_key_id"].encode())
    conn.start_handshake()
    session_id = secrets.token_bytes(4)
    frame = b"\x01" + session_id + conn.write_message()
    started = time.time()
    sock.sendall(struct.pack(">H", len(frame)) + frame)
    sock.settimeout(HANDSHAKE_TIMEOUT_S)
    try:
        header = recv_exact(sock, 2)
        reply = recv_exact(sock, struct.unpack(">H", header)[0])
    except (socket.timeout, RuntimeError):
        sys.exit("No handshake response: the key isn't enrolled, or this isn't the device.")
    if reply[0] != 2 or reply[1:5] != session_id:
        sys.exit(f"Unexpected handshake reply {reply[:5].hex()}")
    conn.read_message(reply[5:])
    print(f"Handshake done in {(time.time() - started) * 1000:.0f} ms")
    return Channel(sock, conn, session_id)


def recv_exact(sock, n):
    data = b""
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            raise RuntimeError("closed")
        data += chunk
    return data


def run(args):
    state = load_state(args.state)
    if "client_private" not in state:
        sys.exit(f"No enrolled key in {args.state}: run `setup` first.")
    host, port = args.host, args.port
    if host is None:
        found = probe(state["device_key_id"])
        if state["device_key_id"] not in found:
            sys.exit("The device didn't answer the probe; pass --host.")
        host, port = found[state["device_key_id"]]
        print(f"Found {state['device_key_id']} at {host}:{port}")
    channel = connect(host, port, state)
    platform_id = state["platform_id"]

    end = time.time() + 2
    while time.time() < end:
        msg = channel.receive(0.5)
        if msg:
            print("<", describe(msg))
    if args.lock is not None:
        message_id = next_id()
        # virtual-car BasicCommand.door_lock (1) = DoorLockCommand { lock (1) }.
        command = field_bytes(1, field_varint(1, 1 if args.lock else 0))
        channel.send(app_to_device(message_id, platform_id, 4, command))
        print(f"> door {'lock' if args.lock else 'unlock'} ({message_id})")
    end = time.time() + args.listen
    while time.time() < end:
        msg = channel.receive(0.5)
        if msg:
            print("<", describe(msg))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--state", default=".lan-client.json")
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("setup", help="pair, validate and enroll through the BLE mock")
    p.add_argument("--mock", default="127.0.0.1:4242", help="the BLE mock's HTTP address")
    p.set_defaults(func=setup)
    p = sub.add_parser("discover", help="send the UDP probe")
    p.add_argument("--target", default="255.255.255.255")
    p.set_defaults(func=discover)
    p = sub.add_parser("run", help="connect, read the state, send a command")
    p.add_argument("--host")
    p.add_argument("--port", type=int, default=TCP_PORT)
    p.add_argument("--lock", dest="lock", action="store_true", default=None)
    p.add_argument("--unlock", dest="lock", action="store_false")
    p.add_argument("--listen", type=float, default=3, help="seconds to keep printing")
    p.set_defaults(func=run)
    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
