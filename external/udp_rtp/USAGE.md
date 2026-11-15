# Usage

## Tree

```text
include/udp_rtp/  public library headers
src/              library implementation
apps/             udp_sender, udp_receiver, rtp4175_sender, rtp4175_receiver
tests/            zero-dependency unit and loopback tests
```

## Build and test

The release is validated on Ubuntu 24.04 x86-64. From the repository root,
`python scripts/build.py` builds and tests both this library and its Python
bridge. To build this library alone:

```sh
cmake -S external/udp_rtp -B build/udp_rtp -DCMAKE_BUILD_TYPE=Release
cmake --build build/udp_rtp --parallel
ctest --test-dir build/udp_rtp --output-on-failure
```

## UDP diagnostic tools

In one terminal:

```sh
./build/udp_rtp/udp_receiver --bind 127.0.0.1 --port 5000 --count 100 --test-protocol --pattern prng --seed 42
```

In another:

```sh
./build/udp_rtp/udp_sender --destination 127.0.0.1 --port 5000 --count 100 --datagram-size 1200 --test-protocol --pattern prng --seed 42
```

The test protocol is optional; library UDP calls remain ordinary datagram
sends. One `send()` call maps to one UDP datagram.

## RFC 4175 RTP tools and SDP

Start the receiver, then send deterministic YUYV frames:

```sh
./build/udp_rtp/rtp4175_receiver --bind 127.0.0.1 --port 5004 --width 640 --height 480 --fps 30000/1001 --count 10 --verify-pattern --raw-out received.yuyv
./build/udp_rtp/rtp4175_sender --destination 127.0.0.1 --port 5004 --width 640 --height 480 --fps 30000/1001 --count 10 --sdp-out stream.sdp
```

Use the sender-generated SDP at the receiver instead of repeating the format:

```sh
./build/udp_rtp/rtp4175_receiver --bind 127.0.0.1 --sdp-in stream.sdp --count 10 --verify-pattern
```

Width, height, frame rate, payload type, and SSRC are runtime configuration.
Change format only between frames and coordinate it out of band with the peer.

## Data layout and MTU

Application frames are packed YUYV pgroup pairs:

```text
memory: Y0 Cb0 Y1 Cr0
wire:   Cb0 Y0 Cr0 Y1
```

`--path-mtu` is the maximum IP packet size; the default is 1500. The UDP path
rejects oversized payloads by default and only permits IP fragmentation with
the explicit UDP `--allow-fragmentation` option. RFC 4175 packetization always
accounts for IP, UDP, RTP, extended-sequence, and scan-line headers and never
splits a pgroup. A value such as `--path-mtu 9000` supports jumbo-capable paths
but does not make a physical link/path jumbo-capable.

## Library sketch

```cpp
udp_rtp::net::udp_sender sender;
sender.open({.destination = {"192.0.2.10", 5000}});
const auto sent = sender.send(payload_bytes);
```

`payload_bytes` is a `std::span<const std::byte>`. Check every returned
`result`/send status; expected network and validation failures do not throw.

## Limitations

- RTCP, multicast/session policy, and a full RFC 8866 SDP implementation are
  out of scope.
- Only progressive 8-bit `YCbCr-4:2:2` with YUYV application buffers is
  supported. RTP padding, header extensions, and CSRC lists are rejected.
- The SDP subset handles one raw-video media description. Format changes are
  not inferred from packet traffic.
- Jumbo tests validate sizing and loopback behavior, not a physical network's
  jumbo capability.
