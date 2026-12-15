---
type: codebase
description: C++ byte-stream transport for the servo bus — Unix UART, TCP, and a record/playback proxy used by hardware-free tests.
source: packages/runtime/drqp_serial
source_digest: sha256:70ee09748feab56c8f8cbbb16ac196605a12db8636a056d0ef689496229e54f6
verified:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
stale_after: 2027-03-15
generated:
  by: claude-code/fable-5.2
  at: 2026-12-15T03:09:07Z
sources:
- id: code
  resource: packages/runtime/drqp_serial
---

# drqp_serial

"A collection of classes to work with UART ports on Unix and via TCP", built on
Boost.Asio. It gives the servo driver an Arduino-style `Stream` /
`SerialProtocol` interface. It can also record a real session to JSON, or replay
one byte-exactly, so the driver tests run without hardware.

## Public surface

- `Stream` and `SerialProtocol`: the abstract byte-stream interfaces
  (`available`, `readBytes`, `writeBytes`, `begin(baud, transferConfig)`).
- `makeSerialForDevice(address)`: builds a transport from an address string.
- `UnixSerial`, `TcpSerial`, `RecordingProxy::SerialRecordingProxy`, and
  `RecordingProxy::SerialPlayer`: the concrete transports.
- `decodeSerialTransferConfig(byte)`: converts the Arduino framing bitmask into
  Boost.Asio options.

## How it works

`makeSerialForDevice` parses an address grammar:

- `playback|<file>`: a `SerialPlayer` that replays a JSON recording.
- A path starting with `/`: a `UnixSerial` opened at 115200 baud.
- Anything else: `host[:port]`, a `TcpSerial` with the port defaulting to 2022.
- A `|<file>` suffix on a real device wraps it in a `SerialRecordingProxy` that
  records the traffic.

The recording format is written and read with `drqp_rapidjson`.

`UnixSerial` and `TcpSerial` each own a `boost::asio::io_context` and run every
read and write through `doWithTimeout`. It arms a `boost::asio::steady_timer`
with the transport's `std::chrono::milliseconds` timeout, starts the
asynchronous operation, and pumps `io_context::run_one()` until the operation
completes or the timer expires. The default timeout is 500 ms for `UnixSerial`
and 5000 ms for `TcpSerial`; `setTimeout` / `getTimeout` change and read it.

The library target links its `package.xml` build dependencies through
`drqp_target_dependencies` from `packages/cmake/TargetDependencies.cmake`.

## Depends on

- Boost (Asio).
- `drqp_rapidjson`.
- [packages/cmake](../cmake.md).

## Invariants & gotchas

- The recording proxy assumes a master/slave UART exchange: a write, followed by
  reads, like HTTP request/response. It cannot record unsolicited traffic.
- A parity field of `01` in the framing byte is reserved and throws
  `std::invalid_argument`.

## Key references

Verified anchor points (line numbers as of 2026-12-15):

- `packages/runtime/drqp_serial/include/drqp_serial/Stream.h:27` — `Stream`
- `packages/runtime/drqp_serial/include/drqp_serial/SerialProtocol.h:53` —
  `SerialProtocol`
- `packages/runtime/drqp_serial/src/SerialFactory.cpp:28` —
  `makeSerialForDevice`
- `packages/runtime/drqp_serial/src/SerialFactory.cpp:36` — `playback` address
  branch
- `packages/runtime/drqp_serial/include/drqp_serial/SerialRecordingProxy.h:33` —
  master/slave assumption
- `packages/runtime/drqp_serial/include/drqp_serial/SerialPlayer.h:36` —
  `SerialPlayer`
- `packages/runtime/drqp_serial/include/drqp_serial/SerialTransferConfig.h:51` —
  `decodeSerialTransferConfig`
- `packages/runtime/drqp_serial/src/AsioCommon.h:58` — `doWithTimeout`
- `packages/runtime/drqp_serial/src/UnixSerial.cpp:35` — `UnixSerial` default
  timeout
- `packages/runtime/drqp_serial/include/drqp_serial/TcpSerial.h:52` —
  `TcpSerial` default timeout
- `packages/runtime/drqp_serial/CMakeLists.txt:42` — `drqp_target_dependencies`
