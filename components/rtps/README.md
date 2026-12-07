# RTPS

[![Badge](https://components.espressif.com/components/espp/rtps/badge.svg)](https://components.espressif.com/components/espp/rtps)

ESPP component that integrates the [embeddedRTPS](https://github.com/embedded-software-laboratory/embeddedRTPS)
RTPS/DDS stack into the ESPP ecosystem, behind an idiomatic `espp::RtpsParticipant`
facade. Any platform that can build ESPP — ESP32, Linux, macOS, Windows — can use
it to interoperate with **ROS 2** nodes (rmw_fastrtps_cpp or rmw_cyclonedds_cpp) or any DDS participant on
the network over the standard RTPS wire protocol.

It provides three messaging patterns, all validated against live ROS 2 (Jazzy):

- **Pub/sub** — topic-based, best-effort or reliable (HEARTBEAT/ACKNACK). A best-effort reader never asks for a resend, but still rejects a duplicated or reordered sample (anything not above the highest sequence number already received from that writer, RTPS 2.5 8.4.12.1).
- **Services (RMI)** — request/reply with correlated responses.
- **Actions (AMI)** — long-running goals with feedback, result, and cancellation.

Each has a **typed** layer (reflectable structs, no manual bytes) and a
**byte-level** layer. Services and actions come in a ROS 2-interoperable flavour
and a lean **native** (espp ↔ espp) flavour.

The upstream embeddedRTPS library hard-depends on FreeRTOS and lwIP; this
component removes those by routing all socket, task, and synchronisation through
ESPP's platform-agnostic `UdpSocket`, `Task`, `ThreadPool`, and `SocketReactor`.
On ESP32 those map to lwIP + FreeRTOS; elsewhere to the host OS. Micro-CDR is
gone — (de)serialization uses ESPP's reflection-driven `cdr`.

> **History:** this component was developed as `rtps_embedded` alongside an
> earlier from-scratch `rtps`; it is now the single `rtps` component. See
> [`REFACTOR_PLAN.md`](REFACTOR_PLAN.md) and [`RMI_AMI_DESIGN.md`](RMI_AMI_DESIGN.md).

---

## Architecture

The only platform-specific code is `EsppTransport`; everything above it is
portable C++23. The `espp::` facade is a thin, typed surface over the `rtps::`
engine.

```mermaid
flowchart TD
    U["User code / ROS 2 peer"]

    subgraph facade["espp:: facade (typed + byte-level)"]
        direction TB
        PS["Publisher / Subscriber (typed)"]
        SVC["ServiceServer / ServiceClient"]
        ACT["ActionServer / ActionClient"]
        RP["espp::RtpsParticipant"]
        PS --> RP
        SVC --> RP
        ACT --> RP
    end

    subgraph engine["rtps:: engine (embeddedRTPS, de-vendored)"]
        direction TB
        DOM["rtps::Domain — packet routing + discovery"]
        PART["rtps::Participant"]
        WR["rtps::Writer (history + HEARTBEAT)"]
        RD["rtps::Reader (ACKNACK + delivery)"]
        DISC["SPDP + SEDP discovery agents"]
        DOM --> PART --> WR & RD
        DOM --> DISC
    end

    subgraph plat["platform adapter (the ONLY porting layer)"]
        direction TB
        TR["rtps::EsppTransport"]
        SOCK["espp::UdpSocket × N ports"]
        REACT["espp::SocketReactor → espp::ThreadPool (QosBand priority)"]
        CDR["espp::cdr (reflection CDR/XCDR)"]
        TR --> SOCK --> REACT
    end

    U --> facade --> engine --> plat
    WR -. serialize .-> CDR
    RD -. deserialize .-> CDR
```

| Build target | Socket backend | Task backend |
|---|---|---|
| ESP32 | lwIP (via ESP-IDF) | FreeRTOS |
| Linux / macOS / PC | POSIX sockets | `std::thread` |

On ESP32, two lwIP defaults get in the way of a ROS 2 peer and are worth
copying from `example/sdkconfig.defaults`: IP reassembly is **off**
(`CONFIG_LWIP_IP4_REASSEMBLY`), and FastDDS / CycloneDDS send any sample under
64 KB as one IP-fragmented datagram, so without it a sample bigger than one MTU
never reaches the engine; and the socket mailboxes (`CONFIG_LWIP_UDP_RECVMBOX_SIZE`,
6 by default) drop the tail of a burst of fragments. A third: lwIP does not
verify UDP checksums on receive by default (`CONFIG_LWIP_CHECKSUM_CHECK_UDP`),
so a corrupted datagram reaches the engine as valid data. All three came out
of the QEMU interop matrix (`interop/qemu`).

Services and actions are **pure library code** over pub/sub — the only wire
addition is a `related_sample_identity` inline QoS on service request/reply (for
ROS 2 correlation). Actions add no wire primitive at all: they compose services
and topics.

```mermaid
flowchart LR
    subgraph patterns["Messaging patterns → RTPS primitives"]
        direction TB
        P1["Pub/sub"] --> W1["1 reliable/best-effort topic"]
        P2["Service (RMI)"] --> W2["2 topics (rq/rr) + related_sample_identity"]
        P3["Action (AMI)"] --> W3["3 services + 2 topics (feedback/status)"]
        P4["Native service"] --> W4["2 es_rq/es_rr topics + 20-byte in-band header"]
        P5["Native action"] --> W5["goal svc + cancel svc + 1 feedback topic (5 endpoints/side vs ROS 2's 8)"]
    end
```

---

## Quick-start (typed facade)

```cpp
#include "rtps_participant.hpp"
#include "rtps_pubsub.hpp"   // typed Publisher<T> / Subscriber<T>
#include "rtps_service.hpp"  // typed ServiceServer / ServiceClient
#include "rtps_action.hpp"   // typed ActionServer  / ActionClient

// Any reflectable struct is a message - fields map straight to CDR.
struct StringMsg  { std::string data; };
struct AddReq     { int64_t a, b; };
struct AddResp    { int64_t sum; };

espp::RtpsParticipant participant({.interface_address = "192.168.1.10"});
participant.start();

// Pub/sub
espp::Publisher<StringMsg>  pub(participant, {.topic = "rt/chatter",
                                              .type_name = "std_msgs::msg::dds_::String_",
                                              .reliability = espp::RtpsParticipant::Reliability::RELIABLE});
espp::Subscriber<StringMsg> sub(participant, {.topic = "rt/chatter",
                                              .type_name = "std_msgs::msg::dds_::String_",
                                              .on_message = [](const StringMsg &m) { /* use m.data */ }});
pub.publish(StringMsg{"hello"});

// Service (RMI) - ros2 service call /add_two_ints ... hits this server
espp::ServiceServer<AddReq, AddResp> server(participant, {
    .service = "/add_two_ints", .type_name = "example_interfaces::srv::dds_::AddTwoInts",
    .handler = [](const AddReq &r) { return AddResp{r.a + r.b}; }});
espp::ServiceClient<AddReq, AddResp> client(participant, {
    .service = "/add_two_ints", .type_name = "example_interfaces::srv::dds_::AddTwoInts"});
client.wait_for_server(std::chrono::seconds(5)); // a call before a server is matched is refused
if (auto resp = client.call(AddReq{7, 35}, std::chrono::seconds(1))) { /* resp->sum == 42 */ }
```

`interface_address` is the IPv4 address of the interface to use (auto-detected on
the host when empty; required on ESP targets). A peer on several networks (a ROS 2
host with Ethernet, Wi-Fi and a VPN) announces one unicast locator per interface,
and the participant keeps the one on its own network. That network is defined by
`interface_netmask` (`"255.255.128.0"` or `"17"`): on the host it defaults to the
netmask of the interface that owns `interface_address`; on ESP targets it defaults
to a /24, so pass the netif's netmask (e.g. `board.ethernet_netmask()`) when the
network is not a /24.

For ROS 2 interop use ROS 2 naming: topic `rt/<name>`, type `<pkg>::msg::dds_::<Type>_`.
The full request/reply + goal APIs (including the three client call styles and the
native protocol) are documented in
[`doc/en/protocols/rtps_rmi_ami.rst`](../../doc/en/protocols/rtps_rmi_ami.rst).

### Byte-level API

The typed wrappers are thin layers over `espp::RtpsParticipant`'s byte-level
methods (`add_writer`/`add_reader`/`publish`, `add_service_server`/`_client`,
`add_action_server`/`_client`, and the `add_native_*` variants), which take/return
CDR-encapsulated `std::span<const uint8_t>`. Use those for dynamic types.

Python bindings expose the same surface via the `espp` module (see
[`python/rtps_rpc_demo.py`](../../python/rtps_rpc_demo.py)).

---

## Configuration

Capacity limits are chosen at build time by a **limits profile** header; storage
policy, fragmentation, and the RPC layer are separate, independent knobs. On
ESP32 these are ESP-IDF menuconfig options (under `RTPS`); on host they default
via `include/rtps/config.hpp`.

| Knob | Options / default | Effect |
|---|---|---|
| `RTPS_LIMITS_PROFILE` | `embedded` (default) / `host` / `host_large` | Compile-time endpoint/history capacity caps (`config_esp32.hpp` / `config_desktop.hpp` / `config_host_large.hpp`). Wire-neutral. |
| `RTPS_STORAGE_DYNAMIC` | off on ESP32 / on host | Static `std::array` history (zero-heap, drop-oldest) vs heap-backed `std::deque` (grows). Orthogonal to the profile. |
| `RTPS_ENABLE_FRAGMENTATION` | off on ESP32 / on host | DATA_FRAG for samples > ~64 KB (interoperates with FastDDS/ROS 2). |
| `RTPS_ENABLE_RPC` | on (default) | Compile in services + actions (RMI/AMI). Disable to drop that code + its threads on a pure-pub/sub device. |
| `RTPS_RECEIVE_BUFFER_SIZE` | 0 = automatic (1472 on ESP32 without lwIP IPv4 reassembly; 8 KB with it; 65507 bytes, the largest UDP payload, with fragmentation) | The most of one UDP datagram the transport reads. The socket reactor keeps one buffer of this size per receive worker and reuses it, so receiving never allocates per datagram. A longer datagram is truncated: raise it only for unfragmented samples bigger than one MTU (IPv4 reassembly on, or another participant on the same chip). |
| `RTPS_DOMAIN_ID` | 0 | Default DDS domain id (the `ROS_DOMAIN_ID` equivalent, 0..232). Derives the port base `7400 + 250 * id` and GUID prefix byte 9, so every participant on a domain must use the same value. The id of every participant that leaves `RtpsParticipant::Config::domain_id` unset. |
| (runtime) `RtpsParticipant::Config::domain_id` | unset = `RTPS_DOMAIN_ID` | Per-participant domain id (0..232; `start()` refuses a higher one). Participants on different domains in one process do not see each other, and every participant announces its domain (`PID_DOMAIN_ID`) and ignores an announcement naming another one, so a static peer list or a relay that reaches another domain's ports does not join the two (an announcement without the id is taken to be on the receiver's domain, as in Cyclone DDS and Fast DDS). `RtpsParticipant::domain_id()` reports the id in use. In Python: `Config(domain_id=...)`. |
| `RTPS_THREAD_POOL_READER_PRIO` | 0 = profile default (5 on ESP32) | FreeRTOS priority of the transport's worker pool and reactor tasks, which send and receive all traffic (see [Priority scheduling](#priority-scheduling-bands-dedicated-ports-dscp)). |
| `RTPS_THREAD_POOL_READER_STACKSIZE` | 0 = profile default (8192 on ESP32) | Stack of those tasks (they also run every reader and matched callback). ESP only: a host `std::thread` uses the platform default stack. |
| `RTPS_SPDP_WRITER_PRIO` / `RTPS_SPDP_WRITER_STACKSIZE` | 0 = profile default (5 / 4096 on ESP32) | Priority and stack of the protocol task (`rtps_protocol`: SPDP announcements, reliable-writer HEARTBEATs, liveliness checks). The stack is raised to at least 4096 before the task is created; ESP only, as above. |
| (runtime) `RtpsParticipant::Config::tasks` | the above | Per-participant overrides of the same tasks - an `espp::Task::BaseConfig` (stack, priority, core id) for the receive workers (and their count), the reactor, the transport's job-retry task and the protocol task; an unset entry keeps the Kconfig default. An action server's execute workers are configured by `ActionConfig::execute_workers` / `execute_task`. |
| `RTPS_SPDP_RESEND_PERIOD_MS` | 0 = profile default (2000 on ESP32) | Participant announcement period. Keep it well below the announced lease. |
| `RTPS_SPDP_CYCLECOUNT_HEARTBEAT` | 0 = profile default (2) | Remote liveliness is checked every `(n + 1)` announce rounds. |
| `RTPS_SF_WRITER_HB_PERIOD_MS` | 0 = profile default (4000 on ESP32) | RELIABLE writer HEARTBEAT period (a quarter of it while a reader has unacknowledged changes). |
| `RTPS_SFR_ACKNACK_MIN_INTERVAL_MS` | 0 = profile default (100) | Shortest gap between a RELIABLE reader's ACKNACKs to one writer: HEARTBEAT answers are coalesced to one per interval while samples are missing, and a HEARTBEAT with the FinalFlag gets none when nothing is. |
| `RTPS_SPDP_DEFAULT_REMOTE_LEASE_DURATION_S` | 0 = profile default (5 on ESP32) | The lease we announce for ourselves, and the lease assumed for a peer that announces none. |
| `RTPS_SPDP_MAX_REMOTE_LEASE_DURATION_S` | 0 = profile default (90 on ESP32) | Cap on a remote participant's lease: a silent peer is dropped after `min(its lease, this)`. |

The timing and task options live under `RTPS -> Discovery and reliability
timing (advanced)` and `RTPS -> Tasks (advanced)`; the capacity caps under
`RTPS -> Custom capacity overrides (advanced)` (next section). They change only
when messages are sent and how the engine's tasks run, never any bytes on the
wire. The announced lease must comfortably exceed the announcement period
(peers drop a participant whose announcements they miss for a whole lease), and
a remote lease cap below a peer's announcement period drops that peer while it
is alive.

A participant's GUID prefix on an ESP target is its MAC, the participant id,
the vendor id, the domain id and two incarnation bytes drawn when the Domain
is constructed (`rtps::Domain::guidIncarnation()`), so a board that reboots -
or an application that recreates its Domain - is a new participant to its
peers: what RTPS requires, since every writer of the restarted board numbers
its samples from 1 again and a peer still holding the old incarnation would
ignore them until its lease ran out. The previous incarnation is kept in RTC
memory (`.noinit` RAM on chips without it), which survives a software reset -
one per domain id and participant id, so participants on several domains each
dispose their own - and is disposed, as that incarnation, on the first
announce cycles, so such
peers forget it at once (after a power-on there is nothing to dispose; the
old incarnation then expires with its lease). A peer
that does reuse a prefix across a restart - this engine's boards never do, but
a stack that derives its prefix from stable hardware identifiers would - is
recognised by the sequence number of its announcements falling far below what
it had reached, and rediscovered on the spot.

### When an IP address changes

A **peer** whose address changes while it keeps its participant (a DHCP client
given another address at renewal) replaces its announcement in place: the same
GUID prefix, its SPDP sequence numbers going on, other unicast locators. The
participant follows it without forgetting it: the peer's locators, the proxies
of its builtin and user endpoints at ours (including endpoints that announce no
locator of their own and use the participant's default, as Cyclone DDS does),
and the records of endpoints we have not matched yet all move to the new
address, and nothing is unmatched. Only an announcement numbered above the
newest one moves it, so one delayed in the network cannot move it back. An
endpoint re-announced in SEDP with another locator is followed the same way.

**This participant** moves to a new address with
`RtpsParticipant::set_interface_address(address, netmask)`, or by itself on ESP
targets with `Config::follow_interface_address_changes = true` (it follows
`IP_EVENT_STA/ETH/PPP_GOT_IP` with `ip_changed` set for the netif that had its
address when it started). The participant is not rebuilt: its sockets are bound to
`INADDR_ANY` and stay as they are, no task, pool or endpoint is created or
destroyed (a move can be repeated without the heap growing; only short-lived
bookkeeping, such as the list of calls it gives up on, is allocated meanwhile),
and every writer, reader, service and action stays valid. It does take a **new identity**
(new incarnation bytes in its GUID prefix) and disposes the old one, as a board
does after a reboot: a peer that only saw new locators under the old identity
would keep its discovery traffic on the old address (Cyclone DDS, and Fast DDS
with simple discovery, never re-point a known participant's discovery
endpoints), while a new participant is discovered at once by every stack. What
the application sees:

- the matches are made again: matched counts drop to zero and come back, within
  a fraction of a second on a LAN once the new address is up;
- samples published while the peers rediscover it do not reach them, and the
  writers' histories are dropped - to the peers they are new writers, so
  nothing written for the old identity is sent again (no duplicates);
- service and action client calls in flight fail at once (`call()` returns
  `std::nullopt`, `call_async()`'s `on_abandon` runs, a ROS 2 action goal ends
  `ABORTED`): their replies would be addressed to the old identity. Retry them;
- requests in flight to this participant's servers may be lost with the old
  identity, as in any network outage.

Call it from a task of your own, not from an RTPS callback on the receive path
(it waits for the receive handlers and returns false there).

So that addresses change as rarely as possible, give RTPS / ROS 2 nodes stable
addresses where you control the network: a static address or a DHCP
reservation, or at least a long lease. An ESP-IDF DHCP server (for example a
SoftAP) hands out 120-minute leases by default and keeps them in RAM, so after
it restarts it can give a renewing client another address. Raise the lease
with `esp_netif_dhcps_option(netif, ESP_NETIF_OP_SET,
ESP_NETIF_IP_ADDRESS_LEASE_TIME, &lease, sizeof(lease))` (in units of
`CONFIG_LWIP_DHCPS_LEASE_UNIT`, 60 s by default) before starting the server.

### Internal RAM on a busy domain

On an ESP32 with PSRAM, the first thing to run out is the byte-addressable
internal RAM (`MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT`). Every new task's stack
and every FreeRTOS lock behind a `std::mutex` / `std::condition_variable`
comes from it, so when it runs out the device fails creating one of those,
far from the cause: `pthread: Failed to create task!` and an abort, or an
abort inside `pthread_cond_init`.

The cause to look for is received datagrams waiting in lwIP. The engine
listens on four sockets (metatraffic and user traffic, multicast and unicast,
plus one per dedicated endpoint port; see
[Priority scheduling](#priority-scheduling-bands-dedicated-ports-dscp)),
and lwIP holds up to `CONFIG_LWIP_UDP_RECVMBOX_SIZE` datagrams per socket
until the engine's receive workers read them. Where a waiting datagram's
memory comes from depends on the network driver. The Ethernet driver of
QEMU's emulated MAC allocates a 1522-byte buffer per received frame with plain
`malloc()` (see the [QEMU board component](../qemu/README.md#receive-buffers-and-memory)).
That is below `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL` (4096 by default), so the
frames land in internal RAM.

The traffic comes in bursts when a participant creates endpoints on a busy
domain. Every new endpoint is announced to every live peer, and they all
answer at once with discovery data, HEARTBEATs and their history. A
participant that boots before its peers spreads this out, but one that joins,
or is recreated on, a running domain takes it all while it builds its
endpoints. In the QEMU interop suite, a participant recreated next to a dozen
ROS 2 peers lost 8-12 KB of internal RAM per endpoint this way, against about
1 KB on an empty domain. Eventually creating a task failed and the device
aborted.

On a busy domain:

- with PSRAM, set `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL` below the frame size
  (the QEMU firmware uses 1024) so received frames go to PSRAM while small
  allocations stay internal; without PSRAM, keep
  `CONFIG_LWIP_UDP_RECVMBOX_SIZE` x sockets x 1.5 KB within budget;
- keep `CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL` large enough for the tasks and
  locks the application creates at runtime (the QEMU firmware reserves 64 KB);
- let lwIP allocate from PSRAM (`CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP`); on
  Wi-Fi this also moves the driver's dynamic receive buffers there;
- create the endpoints right after the participant starts, as one batch, and
  measure there: that is where the low point is;
- watch `heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)`
  rather than the `MALLOC_CAP_INTERNAL` total, which on the ESP32 includes IRAM
  that neither stacks nor byte accesses can use.

The QEMU interop firmware (`interop/qemu`) logs this figure after each
endpoint it creates (`RTPSTEST dram <endpoint> free= min= largest= tasks=`),
on first boot and after its in-process restart, so a regression shows up in
the CI device log. Its `sdkconfig.defaults` explains each of the memory and
lwIP options it sets.

### Per-limit capacity overrides

Every capacity cap in the profile headers can be raised (or lowered)
**individually** on top of the selected profile - so a system that only needs
more BEST_EFFORT writers does not have to pay the RAM for a whole relaxed
profile. Each cap `NAME` is overridable via an `RTPS_CFG_<NAME>` compile
definition (see the `RTPS_CFG_*` blocks in `include/rtps/config_*.hpp` for the
full knob list; the timing, task and domain-id settings of the table above use
the same mechanism and the same host-side override list):

- **ESP-IDF**: menuconfig, `RTPS -> Custom capacity overrides (advanced)` -
  each option overrides one cap; `0` keeps the profile default.
- **Host (espp.cmake / lib build)**: pass a semicolon list, e.g.
  `-DRTPS_LIMIT_OVERRIDES="NUM_STATELESS_WRITERS=16;HISTORY_SIZE_STATEFUL=20;DOMAIN_ID=3"`.

The overrides must be applied when **compiling the rtps sources** (the pools
are sized inside the library); both mechanisms above do this and propagate the
same values to consumer translation units. Defining `RTPS_CFG_*` for only a
consumer TU (e.g. before including the headers in application code) would
silently disagree with the library and must be avoided. All caps are
capacity-only and change no bytes on the wire.

Note the builtin discovery endpoints consume slots from the same pools: 1
stateless writer + 1 stateless reader for SPDP and 2 stateful writers + 2
stateful readers for SEDP (which also count against the per-participant caps) -
so size pools as "usable + builtins". `add_writer()`/`add_reader()` report the
bound limits, the reserved slots, and the usable counts when a creation fails.

`HISTORY_SIZE_STATEFUL` also sizes the two SEDP writers, which keep one change
per live user endpoint of the participant: with static storage it must be at
least `NUM_WRITERS_PER_PARTICIPANT - 3` and `NUM_READERS_PER_PARTICIPANT - 3`
(a `static_assert` in `config.hpp` enforces it), since an SEDP writer never
overwrites a live announcement - when its history is full it gives up a sent
dispose first and otherwise refuses the announcement, failing the endpoint
creation instead of silently un-discovering the oldest endpoint.

For a **fully custom profile**, the source-level escape hatch is defining
`RTPS_CONFIG_HEADER` to your own header path (it replaces the profile header
entirely).

---

## Priority scheduling (bands, dedicated ports, DSCP)

Every transport channel is dispatched through the `SocketReactor`/`ThreadPool`
at a **priority band** (`espp::QosBand`). Defaults: metatraffic (SPDP/SEDP
discovery) at `High` — so discovery stays responsive when user traffic backs the
pool up — and the shared user channels at `Normal`. Both are configurable
(`RtpsParticipant::Config::metatraffic_band` / `user_traffic_band`); apart from
the two default changes below, an unconfigured participant behaves exactly as
before:

1. **Metatraffic elevation** — discovery dispatches at `High` instead of
   `Normal` (above).
2. **Bounded transport pool queue** — the transport's worker-pool queue is now
   bounded (64 jobs) instead of unbounded. Under sustained overload a
   submission is rejected rather than growing an unbounded heap backlog;
   rejection is a real backpressure signal that the reactor (re-arm the socket
   on the next `select()`) and the deferred/guaranteed retry paths recover
   from without loss. This changes behavior only under extreme overload, where
   the previous unbounded queue would have grown memory without bound.

Since all of a participant's user traffic shares one user-unicast port,
per-endpoint priority uses **dedicated ports**: give a writer/reader config a
non-default `band` (or a `dscp`) and the endpoint gets its own unicast port —
allocated deterministically at `7400 + 250*domain + 100 + n`, probing at most
16 consecutive candidates per request (reuse-disabled bind) from an advancing
cursor; if the whole window is occupied the endpoint falls back to the shared
user port and the next request resumes past the window — whose socket runs at
the endpoint's band and is
optionally DSCP-marked (`espp::Dscp`, e.g. `Dscp::Ef`; the endpoint also sends
from this socket, so the marking applies to its outgoing traffic). The
endpoint's SEDP announcement carries the dedicated port as its standard
per-endpoint unicast locator (`PID_UNICAST_LOCATOR`), which FastDDS/ROS 2 honor
— the wire format is unchanged, only the announced port value differs.

Dedicated ports are **rationed** (`Config::max_prioritized_endpoint_ports`,
default 4; each is one fd, and lwIP on ESP32 has ~10 total with 4 already used
by the participant). Past the cap — or with
`Config::enable_dedicated_endpoint_ports = false` — a banded endpoint logs a
warning and falls back to the shared port; banded *readers* then get
**deferred banded dispatch**: samples are queued (bounded, 32/reader) and the
callback is re-submitted to the transport pool at the reader's band, one
in-flight delivery per reader, preserving per-reader order. `Normal` endpoints
keep the original inline delivery path.

`ServiceConfig`/`ActionConfig` accept the same `band`/`dscp`: a service applies
them to both of its endpoints (request + reply); an action passes them to all
of its underlying service/topic endpoints (note a ROS action server is ~8
endpoints — more than the default ration, so most fall back to deferred
dispatch unless the cap is raised).

Bands order work *inside* the transport's worker pool. The pool's tasks
themselves (`rtps_worker_<n>`, plus the `rtps_reactor` `select()` loop) run at
the profile's `THREAD_POOL_READER_PRIO` (5 on ESP32) on no particular core.
Every send and receive goes through them (`publish()` only queues the sample),
so a busy task of higher priority on their core stalls all traffic until it
yields. On ESP-IDF, menuconfig `RTPS -> Transport task priority (advanced)`
sets their priority; `0` keeps the profile default. The reader and matched
callbacks then run at that priority too, so keep them short.

---

## ESPP component dependencies

| Component | Purpose |
|---|---|
| `base_component` | ESPP base class with integrated `espp::Logger` |
| `socket` | `UdpSocket` + `SocketReactor` used by `EsppTransport` |
| `task` | `espp::Task` / `espp::Timer` |
| `thread_pool` | shared worker pool for receive dispatch + async writer work |
| `cdr` | reflection-driven CDR/XCDR (de)serialization |

The engine carries no vendored third-party code and has no direct dependency on
FreeRTOS, lwIP, or any platform library.

---

## Example

See [`example/`](example/) — an ESP32 (esp32-ethernet-kit) node that brings up a
participant over Ethernet and exercises the typed APIs: a `Publisher`/`Subscriber`
pair, a `ServiceServer` (`/add_two_ints`) + `ActionServer` (`/fibonacci`) a ROS 2
client can drive, and a `ServiceClient` + `ActionClient`. A `menuconfig` option
adds a second, self-testing participant. See [`example/README.md`](example/README.md).

## Interop & tests

[`interop/`](interop/) runs a dockerised FastDDS / ROS 2 (Jazzy) matrix — golden
byte-for-byte wire tests, in-process loopbacks (pub/sub, services, actions,
native, typed), and live `ros2 service call` / `ros2 action send_goal` both
directions. It is gated in CI (`.github/workflows/rtps_interop.yml`).
