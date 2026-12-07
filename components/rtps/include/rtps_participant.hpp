#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "base_component.hpp"
#include "dscp.hpp"     // espp::Dscp (per-endpoint outbound marking)
#include "qos_band.hpp" // espp::QosBand (per-endpoint / per-channel priority)
#include "task.hpp"     // espp::Task::BaseConfig (the participant's tasks)
#include "timer.hpp"    // the held-reply deadline timer

// Forward declarations of the embeddedRTPS engine types (see
// components/rtps/include/rtps/). The engine headers are only needed
// by the implementation; users of this facade never touch them directly.
namespace rtps {
class Domain;
class Participant;
class Writer;
class Reader;
class ReaderCacheChange;
class EsppTransport;
} // namespace rtps

// The RPC layer (services + actions, ROS-interoperable and native) is compiled
// in by default. Define RTPS_NO_RPC (the ESP Kconfig option RTPS_ENABLE_RPC=n
// does this via CMake) to exclude it and its std::future use, saving flash on
// devices that only need pub/sub. Pure pub/sub is unaffected.
#if !defined(RTPS_NO_RPC)
#define RTPS_WITH_RPC 1
#endif

namespace espp {

/// @brief RTPS/DDS participant for pub/sub interop with FastDDS and ROS 2.
///
/// An espp-idiomatic facade over the embeddedRTPS engine (the FastDDS/ROS 2
/// interop-proven RTPS implementation vendored in components/rtps).
/// One RtpsParticipant owns one RTPS domain participant: create it with a
/// Config, start() it, then add writers/readers and publish CDR-encapsulated
/// samples. Samples arriving on readers are delivered via the on_sample
/// callback as CDR-encapsulated payload bytes (use the reflection-driven `cdr`
/// component - cdr::serialize / cdr::deserialize - to (de)serialize them).
///
/// For ROS 2 interop, use ROS 2 naming conventions: topic "rt/<name>" and type
/// "<pkg>::msg::dds_::<Type>_" (e.g. topic "rt/chatter" with type
/// "std_msgs::msg::dds_::String_" matches a ROS 2 std_msgs/String subscriber
/// on /chatter).
///
/// The DDS domain id is per participant (Config::domain_id); unset, it is the
/// build's default (menuconfig RTPS -> Domain id, or the host build's
/// RTPS_LIMIT_OVERRIDES DOMAIN_ID; 0 unless changed). Participants on
/// different domains in one process do not see each other.
///
/// Engine limitations that still apply (see components/rtps/REFACTOR_PLAN.md):
/// the announcement/heartbeat periods are compile-time constants - settable
/// per build through menuconfig (RTPS -> Discovery and reliability timing) or
/// the host build's RTPS_LIMIT_OVERRIDES, never per participant - and
/// endpoint counts are bounded by the engine's pools. Multiple
/// RtpsParticipants per process/host work - each probes forward to free
/// unicast ports.
///
/// Priority scheduling: transport channels dispatch at espp::QosBand bands
/// (metatraffic High by default - Config::metatraffic_band; user traffic
/// Normal). Endpoints get per-endpoint priority via WriterConfig::band /
/// ReaderConfig::band (and ServiceConfig / ActionConfig): a banded endpoint is
/// granted a dedicated, band-scheduled (optionally DSCP-marked) unicast port,
/// announced to peers via its SEDP unicast locator; when the dedicated-port
/// ration (Config::max_prioritized_endpoint_ports) is exhausted, banded
/// readers fall back to deferred banded dispatch. See the component README's
/// "Priority scheduling" section.
///
/// \section rtps_participant_ex1 RtpsParticipant Example
/// \snippet rtps_example.cpp rtps participant example
///
/// \section rtps_full_ex1 Full Example (network bring-up + typed pub/sub + RPC)
/// \snippet rtps_example.cpp rtps example
class RtpsParticipant : public BaseComponent {
public:
  /// Callback for samples received on a reader. The span holds the
  /// CDR-encapsulated payload (4-byte encapsulation header + CDR body) and is
  /// only valid for the duration of the callback; copy it if you keep it.
  /// \note Runs on an engine worker thread - return quickly, do not block.
  using sample_callback_t = std::function<void(std::span<const uint8_t> cdr_payload)>;

  /// Callback invoked when a remote endpoint matches one of this participant's
  /// writers (publisher matched) or readers (subscriber matched).
  /// \note Runs on an engine worker thread - return quickly, do not block.
  using matched_callback_t = std::function<void()>;

  /// Reliability QoS for a writer or reader.
  enum class Reliability {
    BEST_EFFORT, ///< Fire-and-forget delivery (stateless endpoint).
    RELIABLE,    ///< HEARTBEAT/ACKNACK acknowledged delivery (stateful endpoint).
  };

  /// Configuration for a writer (publishing endpoint).
  struct WriterConfig {
    std::string topic;     ///< DDS topic name (e.g. "rt/chatter" for ROS 2).
    std::string type_name; ///< DDS type name (e.g. "std_msgs::msg::dds_::String_").
    Reliability reliability{Reliability::BEST_EFFORT}; ///< Reliability QoS.
    /// Nominal per-fragment payload size (bytes) used when a published sample is
    /// too large for a single DATA submessage and is split into DATA_FRAG
    /// submessages. Default 63000 (large: fewer fragments). Lower it toward the
    /// path MTU (e.g. ~1400) for lossy links. Only relevant when fragmentation is
    /// compiled in (always on host; opt-in on ESP32). Ignored for samples that
    /// fit a single DATA submessage.
    uint16_t fragment_size{63000};
    /// Priority band for this writer's endpoint (see espp::QosBand). Two
    /// distinct effects:
    ///   - Outbound pool scheduling (ALWAYS applies, no dedicated port
    ///     needed): the writer's progress()/send work is submitted to the
    ///     transport pool at this band, so a higher-band writer's outgoing
    ///     DATA is scheduled ahead of lower-band work under load.
    ///   - Inbound socket dispatch (requires a DEDICATED unicast port): a
    ///     non-Normal band (or a set dscp) requests a dedicated port so
    ///     inbound protocol traffic addressed to it (ACKNACKs from reliable
    ///     readers) is dispatched at this band and outgoing DATA leaves from
    ///     that socket. Rationed - see Config::max_prioritized_endpoint_ports;
    ///     when no dedicated port is available only the inbound-dispatch part
    ///     is lost (ACKNACKs share the participant's user-unicast port), while
    ///     the outbound pool scheduling above still applies.
    espp::QosBand band{espp::QosBand::Normal};
    /// Optional DSCP code point (e.g. espp::Dscp::Ef) marking the traffic this
    /// writer SENDS. Requires (and by itself requests) a dedicated port, since
    /// DSCP is per-socket; ignored when none could be allocated.
    std::optional<espp::Dscp> dscp{};
  };

  /// Configuration for a reader (subscribing endpoint).
  struct ReaderConfig {
    std::string topic;     ///< DDS topic name (e.g. "rt/chatter" for ROS 2).
    std::string type_name; ///< DDS type name (e.g. "std_msgs::msg::dds_::String_").
    Reliability reliability{Reliability::BEST_EFFORT}; ///< Reliability QoS.
    sample_callback_t on_sample{nullptr};              ///< Called for each received sample.
    /// Priority band for this reader's endpoint (see espp::QosBand). A
    /// non-Normal band (or a set dscp) requests a DEDICATED unicast port,
    /// announced to peers via the endpoint's SEDP unicast locator (standard
    /// DDS, honored by FastDDS/ROS 2), so this reader's samples arrive on
    /// their own socket and are dispatched at this band ahead of Normal
    /// traffic. Rationed - see Config::max_prioritized_endpoint_ports; when no
    /// dedicated port is available (or dedicated ports are disabled) the
    /// reader falls back to DEFERRED banded dispatch: its on_sample runs from
    /// a bounded per-reader queue re-submitted to the transport pool at this
    /// band (ordering preserved, one in-flight callback per reader) instead of
    /// inline on the shared-port receive worker.
    espp::QosBand band{espp::QosBand::Normal};
    /// Optional DSCP code point marking the traffic this reader SENDS (its
    /// ACKNACKs, when reliable). Requires a dedicated port; ignored when none
    /// could be allocated.
    std::optional<espp::Dscp> dscp{};
  };

  /// Configuration for the participant.
  struct Config {
    /// DDS domain id (the ROS_DOMAIN_ID equivalent, 0..max_domain_id(), which
    /// is 232): only participants on the same id discover each other, ROS 2
    /// nodes included. It picks the participant's port block (7400 + 250 * id)
    /// and GUID prefix byte 9. Unset, the build's default
    /// (default_domain_id()). start() refuses an id outside 0..max_domain_id().
    /// An int, so a value out of range is refused rather than narrowed onto
    /// another domain (300 would otherwise be 44, and 256 the robots' 0).
    std::optional<int> domain_id{};
    /// IPv4 address of the network interface to use. On the host, leave empty
    /// to auto-detect the first non-loopback IPv4 interface. On ESP targets it
    /// must be set explicitly (e.g. from the WiFi/Ethernet netif IP).
    std::string interface_address{};
    /// Netmask of that interface, as a dotted quad ("255.255.128.0") or a
    /// prefix length ("17"). It decides which of a peer's announced unicast
    /// locators is on our network when the peer has several interfaces. Leave
    /// empty to use the netmask of the interface that owns interface_address
    /// (host), or a /24 on ESP targets - set it from the netif's ip_info
    /// netmask there when the network is not a /24.
    std::string interface_netmask{};
    /// ESP targets: follow the interface's address when it changes (a DHCP
    /// client given another lease). On IP_EVENT_STA/ETH/PPP_GOT_IP with
    /// ip_changed set, for the netif that had interface_address when start()
    /// ran, set_interface_address() is run with the new address and netmask
    /// on the RTPS worker pool. Off by default: the application
    /// may call set_interface_address() itself. No effect on the host.
    bool follow_interface_address_changes{false};
    matched_callback_t on_publisher_matched{nullptr};     ///< A writer gained a remote reader.
    matched_callback_t on_subscriber_matched{nullptr};    ///< A reader gained a remote writer.
    Logger::Verbosity log_level{Logger::Verbosity::WARN}; ///< Facade log verbosity.
    /// Priority band for the metatraffic (SPDP/SEDP discovery) channels. High
    /// by default so discovery dispatch stays responsive when user traffic
    /// backs the worker pool up; set to QosBand::Normal for the exact pre-band
    /// behavior.
    espp::QosBand metatraffic_band{espp::QosBand::High};
    /// Priority band for the shared user-traffic channels (user unicast +
    /// user multicast). Normal by default (pre-band behavior).
    espp::QosBand user_traffic_band{espp::QosBand::Normal};
    /// Allow endpoints with a non-Normal band (or a dscp) to get a dedicated
    /// unicast port (see WriterConfig::band / ReaderConfig::band). Disable to
    /// force every banded endpoint onto the shared user port (readers then use
    /// deferred banded dispatch).
    bool enable_dedicated_endpoint_ports{true};
    /// Cap on dedicated endpoint ports. Each consumes one UDP socket/fd - on
    /// ESP32, lwIP's CONFIG_LWIP_MAX_SOCKETS defaults to ~10 total and the
    /// participant already uses 4 - so dedicated ports are deliberately
    /// rationed. When exhausted, further banded endpoints log a warning and
    /// fall back to the shared port (readers: deferred banded dispatch). The
    /// cap is a TRUE fd bound: a released endpoint's socket counts against it
    /// until its fd actually closes (normally immediate).
    uint8_t max_prioritized_endpoint_ports{4};
    /// How long a service reply may wait for the requester's reply reader to
    /// be matched and to acknowledge the reply writer before it is written
    /// regardless. A client sends its request as soon as ITS side has matched
    /// both endpoints, while this side's reply writer can learn of the
    /// client's reply reader a little later (one more SEDP exchange). A reply
    /// written before that match is never sent to the reader - a VOLATILE
    /// reader takes it for pre-match history - and the call times out; a
    /// Cyclone DDS reader applies that rule to the first HEARTBEAT it
    /// processes, so the reply also waits for the reader's answer to one
    /// (its ACKNACK). Replies are therefore held until then, up to this long
    /// (then written anyway, with a warning). Zero disables the hold.
    std::chrono::milliseconds service_reply_match_timeout{1000};
    /// The participant's tasks, for a core id, a priority or a stack size
    /// other than the compile-time defaults (menuconfig RTPS -> Tasks, which
    /// an unset entry keeps). Every entry is applied at start().
    struct Tasks {
      /// Receive workers: every received datagram's dispatch (discovery,
      /// samples, the user's callbacks for inline readers) and every writer's
      /// send run on one of them. 0 keeps the transport's default (2).
      std::size_t receive_workers{0};
      std::optional<espp::Task::BaseConfig> receive_worker{};
      /// The socket reactor's loop task (select() over every socket).
      std::optional<espp::Task::BaseConfig> reactor{};
      /// The transport's job-retry task (resubmits work a full pool rejected).
      std::optional<espp::Task::BaseConfig> job_retry{};
      /// The protocol task: SPDP announcements and the heartbeat cadence.
      std::optional<espp::Task::BaseConfig> protocol{};
      /// The held-reply deadline timer's task (RPC builds): sweeps the
      /// service replies waiting for their reader every 100 ms (see
      /// service_reply_match_timeout). Created at start(), with the other
      /// tasks, never while traffic is being served.
      std::optional<espp::Task::BaseConfig> reply_hold{};
    };
    Tasks tasks{};
  };

  /// Construct the participant (does not open sockets; see start()).
  /// \param config The participant configuration.
  explicit RtpsParticipant(const Config &config);

  /// Stops the participant (see stop()).
  ~RtpsParticipant();

  RtpsParticipant(const RtpsParticipant &) = delete;
  RtpsParticipant &operator=(const RtpsParticipant &) = delete;
  RtpsParticipant(RtpsParticipant &&) = delete;
  RtpsParticipant &operator=(RtpsParticipant &&) = delete;

  /// Start the participant: bring up the RTPS transport and begin SPDP/SEDP
  /// discovery. Writers and readers can only be added after a successful
  /// start().
  /// \return True on success (false if already started or bring-up failed).
  bool start();

  /// Stop the participant and its discovery/transport threads. Registered
  /// callbacks will not be invoked after stop() returns. Call it from a task
  /// of your own, not from an RTPS callback: subscriber and reply callbacks
  /// run on the engine's worker threads, which stop() tears down (a thread
  /// cannot join itself), and so can on_abandon callbacks - a request pruned
  /// by a send from a callback, or given up on by a move that
  /// Config::follow_interface_address_changes made.
  void stop();

  /// The interface's IPv4 address changed (a DHCP client given another
  /// lease): move the running participant to `address`, in place. It takes a
  /// new identity with it (new GUID-prefix incarnation bytes; the old identity
  /// is disposed, so peers drop it at once and discover the new one within
  /// moments) - a peer that only saw new locators under the old identity
  /// would keep its discovery traffic on the old address (Cyclone DDS, and
  /// Fast DDS with simple discovery, never re-point a known participant's
  /// discovery endpoints). Every writer, reader, service and action stays
  /// valid; the matches are made again, so matched counts drop to zero and
  /// come back. What the application sees:
  ///  - samples published while the peers rediscover it (a fraction of a
  ///    second on a LAN) do not reach them, and the writers' histories are
  ///    dropped (to the peers they are new writers: nothing written for the
  ///    old identity is sent again, no duplicates);
  ///  - service and action client calls in flight fail at once (call()
  ///    returns nullopt, call_async()'s on_abandon runs, an action goal ends
  ///    ABORTED): their replies would be addressed to the old identity;
  ///  - requests in flight to this participant's servers may be lost with the
  ///    old identity, as with any network outage.
  /// Nothing is rebuilt (no task, pool or endpoint is created or destroyed),
  /// so it can be repeated without the heap growing. The calls given up on
  /// finish on the calling thread once the move is done. `netmask` as
  /// Config::interface_netmask (empty: a /24 on ESP targets, the interface's
  /// own on the host). Must not be called from an RTPS callback that runs on
  /// the receive path (a subscriber or reply callback); call it from another
  /// task, or set Config::follow_interface_address_changes on ESP targets.
  /// \param address The new IPv4 address (dotted quad). On the host, empty
  ///        auto-detects again, as start() does.
  /// \param netmask The new network's netmask or prefix length.
  /// \return True when the participant now uses the new address and identity;
  ///         false when not started, the address is invalid, or it was called
  ///         from a receive callback.
  bool set_interface_address(const std::string &address, const std::string &netmask = "");

  /// \return True if the participant has been started and not stopped.
  bool is_started() const { return started_; }

  /// \return The DDS domain id this participant runs on: Config::domain_id,
  ///         or default_domain_id() when that is unset. An int, as configured:
  ///         start() refuses one outside 0..max_domain_id().
  int domain_id() const;

  /// \return The build's default domain id (menuconfig RTPS -> Domain id, or
  ///         the host build's RTPS_LIMIT_OVERRIDES DOMAIN_ID; 0 unless
  ///         changed), used when Config::domain_id is unset.
  static uint8_t default_domain_id();

  /// \return The highest DDS domain id, 232: with UDPv4 the domain's port
  ///         block (7400 + 250 * id) must stay below 65536 (RTPS 2.5
  ///         9.6.1.1). The engine's limit (rtps::MAX_DOMAIN_ID).
  static uint8_t max_domain_id();

  /// Add a publishing endpoint.
  /// \param config The writer configuration.
  /// \return True on success (false when not started, on duplicate topic, or
  ///         when the engine's writer pool is exhausted).
  bool add_writer(const WriterConfig &config);

  /// Add a subscribing endpoint.
  /// \param config The reader configuration.
  /// \return True on success (false when not started or when the engine's
  ///         reader pool is exhausted).
  bool add_reader(const ReaderConfig &config);

  /// Distinct remote writers matched to any local reader on `topic` right now
  /// (add_reader() allows several readers on one topic, e.g. a reliable and a
  /// best-effort one; a writer matched to more than one of them counts once):
  /// the peers' publishers discovery paired with them, as counted by the
  /// engine. A peer that deletes its publisher or leaves the domain drops out
  /// as soon as its dispose arrives, a silent peer when its lease runs out.
  /// \param topic The topic name used in add_reader().
  /// \return The count, 0 when there is no such reader or the participant is
  ///         not started.
  std::size_t matched_writers(const std::string &topic) const;

  /// Remote readers matched to the writer on `topic` right now (see
  /// matched_writers()).
  /// \param topic The topic name used in add_writer().
  /// \return The count, 0 when there is no such writer or the participant is
  ///         not started.
  std::size_t matched_readers(const std::string &topic) const;

  /// Maximum size of a single published CDR payload, in bytes.
  ///
  /// When fragmentation is compiled in (RTPS_ENABLE_FRAGMENTATION - always on
  /// host, opt-in on ESP32) this is the large-sample reassembly cap
  /// (RTPS_MAX_SAMPLE_SIZE: 8 MB host, 256 KB ESP32): samples above one DATA
  /// submessage are split into DATA_FRAG submessages and reassembled by the peer.
  /// When fragmentation is compiled out (ESP32 default) it is bounded by the RTPS
  /// wire format instead: a DATA submessage's length field (octetsToNextHeader)
  /// is 16-bit, so one unfragmented sample cannot exceed 65535 bytes, and
  /// publish() rejects larger samples rather than truncating them.
#if defined(RTPS_ENABLE_FRAGMENTATION)
  static constexpr std::size_t max_payload_size = RTPS_MAX_SAMPLE_SIZE;
#else
  // The largest serialized payload that fits one unfragmented DATA submessage in
  // a single UDP datagram: 65507 (max UDP payload) - 20 (RTPS header) - 12
  // (INFO_TS) - 24 (DATA submessage header) = 65451. Kept in sync with the
  // engine's rtps::MAX_UNFRAGMENTED_PAYLOAD by a static_assert in the .cpp. A
  // larger sample would overflow the datagram and wrap the 16-bit submessage
  // length, so publish() rejects it.
  static constexpr std::size_t max_payload_size = 65451;
#endif

  /// Publish a CDR-encapsulated sample on a topic previously registered with
  /// add_writer().
  /// \param topic The topic name used in add_writer().
  /// \param cdr_payload The CDR-encapsulated sample (4-byte encapsulation
  ///        header + CDR body); copied into the writer's history. Must not
  ///        exceed max_payload_size bytes.
  /// \return True if the sample was accepted into the writer history; false if
  ///         the payload exceeds max_payload_size (see that constant).
  bool publish(std::string_view topic, std::span<const uint8_t> cdr_payload);

  // ---------------------------------------------------------------------------
  // Services (RMI: request/reply), ROS 2 interoperable with both
  // rmw_fastrtps_cpp and rmw_cyclonedds_cpp.
  //
  // A service maps onto a request topic (rq/<name>Request) + a reply topic
  // (rr/<name>Reply), with replies correlated to requests the way the peer does
  // it: the related_sample_identity inline QoS (rmw_fastrtps_cpp, espp) or the
  // {guid, seq} header rmw_cyclonedds_cpp puts inside the payload; the peer's
  // vendor id decides, per request (see RMI_AMI_DESIGN.md). Either way the
  // payloads handed to and returned by user code are CDR-encapsulated, exactly
  // like publish()/on_sample: for ROS 2 the request is a <Service>_Request and
  // the reply a <Service>_Response, with no correlation bytes.
  // ---------------------------------------------------------------------------

#ifdef RTPS_WITH_RPC
  /// Handler for a service server: given a CDR-encapsulated request, return the
  /// CDR-encapsulated reply. Runs on an engine worker thread - return promptly.
  using service_handler_t = std::function<std::vector<uint8_t>(std::span<const uint8_t> request)>;

  /// Configuration for a service server or client.
  struct ServiceConfig {
    std::string service; ///< ROS 2 service name, e.g. "/add_two_ints".
    /// Base DDS service type, e.g. "example_interfaces::srv::dds_::AddTwoInts".
    /// The _Request_/_Response_ suffixes are derived internally.
    std::string type_name;
    /// Priority band applied to BOTH of the service's endpoints: for a server
    /// its request reader + reply writer, for a client its request writer +
    /// reply reader (see WriterConfig::band / ReaderConfig::band for the
    /// dedicated-port / deferred-dispatch semantics; note each banded endpoint
    /// counts against Config::max_prioritized_endpoint_ports).
    espp::QosBand band{espp::QosBand::Normal};
    /// Optional DSCP code point applied to both endpoints' dedicated sockets
    /// (marks the requests/replies this side SENDS).
    std::optional<espp::Dscp> dscp{};
    /// Client only: how long a request may wait for its reply before it is
    /// abandoned - its pending entry is dropped, a call_future() resolves to
    /// std::nullopt, a call_async() callback never runs - so a server that
    /// took the request and died, or a lost reply, cannot grow the pending
    /// table without bound. Checked when the client sends its next request
    /// or counts its pending ones, and at stop(). 0 = never.
    std::chrono::milliseconds request_timeout{std::chrono::seconds { 30 }};
    /// Client only: requests that may be pending at once; one more is refused
    /// (call_async() false, call()/call_future() std::nullopt, logged).
    /// 0 = unlimited.
    std::size_t max_pending_requests{64};
  };

  /// Handle to reply to a service request later (deferred reply). Copyable and
  /// movable; safe to store and fulfill from any thread. reply() sends the
  /// correlated response exactly once (subsequent calls are ignored). Used when
  /// the response is not ready when the request arrives - e.g. an action's
  /// get_result, which must wait for the goal to finish. See
  /// add_service_server_deferred().
  class ServiceResponder {
  public:
    ServiceResponder() = default; ///< Empty/invalid responder.
    /// Send the CDR-encapsulated response, correlated to the original request.
    /// No-op if invalid or already replied.
    void reply(std::span<const uint8_t> response) const;
    bool valid() const { return static_cast<bool>(state_); }

  private:
    friend class RtpsParticipant;
    struct State;
    explicit ServiceResponder(std::shared_ptr<State> state)
        : state_(std::move(state)) {}
    std::shared_ptr<State> state_;
  };

  /// Deferred service handler: invoked with the request and a responder. The
  /// handler may call responder.reply() immediately or store the responder and
  /// reply later (from any thread). Unlike service_handler_t this never blocks a
  /// worker waiting for a slow response.
  using service_deferred_handler_t =
      std::function<void(std::span<const uint8_t> request, ServiceResponder responder)>;

  /// Client handle for calling a service. Obtain one from add_service_client();
  /// it stays valid until the participant is stopped/destroyed.
  class ServiceClient {
  public:
    /// Callback delivering a CDR-encapsulated reply for a call_async() request.
    using reply_callback_t = std::function<void(std::span<const uint8_t> reply)>;

    ~ServiceClient();
    ServiceClient(const ServiceClient &) = delete;
    ServiceClient &operator=(const ServiceClient &) = delete;

    /// Number of service servers matched to this client right now: a server
    /// counts once its request reader has acknowledged our request writer
    /// (every reliable reader sends an ACKNACK when it matches, so this is the
    /// server's own confirmation that it has discovered us; a Cyclone DDS
    /// reader counts once it has answered our heartbeat, since it skips what
    /// the first one it processes announces) and its reply writer is matched
    /// to our reply reader, the two legs rmw_service_server_is_available
    /// checks. 0 until discovery has run, or while the server is away.
    std::size_t server_count() const;

    /// Requests sent and not yet answered. Entries older than
    /// ServiceConfig::request_timeout are dropped first (see there), so this
    /// is bounded by max_pending_requests and returns to 0 after a server
    /// stops answering.
    std::size_t pending_count() const;

    /// Block until at least one server is matched, like rclcpp's
    /// wait_for_service(). \return True once a server is matched, false on
    /// timeout. Do not call from within an engine callback.
    bool wait_for_server(std::chrono::milliseconds timeout) const;

    /// Send a request and invoke on_reply when the correlated reply arrives.
    /// The request is written in the wire form of the servers matched at this
    /// moment (inline QoS for rmw_fastrtps_cpp / espp, the in-payload header for
    /// rmw_cyclonedds_cpp), so with no server matched the call is refused rather
    /// than queued: a reliable writer would replay it to a server matched later,
    /// possibly in the wrong form. Use wait_for_server() first.
    /// \return False if the participant is not started, no server is matched, or
    ///         the request could not be queued. The callback runs on an engine
    ///         worker thread.
    bool call_async(std::span<const uint8_t> request, reply_callback_t on_reply);
    /// Invoked when a request is given up on without a reply: pruned past
    /// ServiceConfig::request_timeout, or abandoned by stop(). Exactly once per
    /// request, never after (or instead of) on_reply, and never when
    /// call_async() returned false (the caller knows then). Runs on the thread
    /// that gave the request up: an engine worker, a later caller of this
    /// client, or stop().
    using abandon_callback_t = std::function<void()>;
    /// call_async() that also learns when the request is given up on, so a
    /// waiter built on it (a future, an event) can be released instead of
    /// pending forever. The two-argument form never calls back for that.
    bool call_async(std::span<const uint8_t> request, reply_callback_t on_reply,
                    abandon_callback_t on_abandon);

    /// Send a request and block until the correlated reply arrives or timeout.
    /// \return The CDR-encapsulated reply, or std::nullopt on timeout/failure.
    ///         Do not call from within an engine callback (it would deadlock).
    std::optional<std::vector<uint8_t>> call(std::span<const uint8_t> request,
                                             std::chrono::milliseconds timeout);

    /// Send a request and return a future that becomes ready with the correlated
    /// reply (or std::nullopt if the request could not be queued). The future
    /// never blocks a worker thread; wait on it (or wait_for a timeout) from the
    /// caller. A pending request without a reply leaves the future unfulfilled
    /// until the participant stops.
    std::future<std::optional<std::vector<uint8_t>>> call_future(std::span<const uint8_t> request);

  private:
    friend class RtpsParticipant;
    struct Impl;
    explicit ServiceClient(std::shared_ptr<Impl> impl);
    /// shared_ptr: deferred drain jobs capture the Impl (see DeferredDispatch),
    /// so it must be shareable and outlive queued work.
    std::shared_ptr<Impl> impl_;
  };

  /// Add a service server. The handler is invoked for each request; its return
  /// value is sent back as the reply, correlated to the requesting client.
  /// \return True on success (false when not started or endpoint creation fails).
  bool add_service_server(const ServiceConfig &config, service_handler_t handler);

  /// Add a service server that replies asynchronously via a ServiceResponder.
  /// Use this when the response may not be ready when the request arrives (e.g.
  /// an action's get_result). \return True on success.
  bool add_service_server_deferred(const ServiceConfig &config, service_deferred_handler_t handler);

  /// Add a service client for calling a service.
  /// \return A client handle, or nullptr on failure (not started / endpoint
  ///         creation failed). Owned by the participant; valid until stop().
  std::shared_ptr<ServiceClient> add_service_client(const ServiceConfig &config);

  // ---------------------------------------------------------------------------
  // Actions (AMI: goal server), ROS 2 interoperable (rmw_fastrtps_cpp and
  // rmw_cyclonedds_cpp, through the services below).
  //
  // An action maps onto 3 services (send_goal, cancel_goal, get_result) + 2
  // topics (feedback, status) - no new wire primitive. Goal/result/feedback
  // payloads are CDR-encapsulated exactly like publish()/services (for ROS 2, the
  // action's Goal/Result/Feedback messages). See RMI_AMI_DESIGN.md.
  // ---------------------------------------------------------------------------

  /// 16-byte action goal id (unique_identifier_msgs/UUID).
  using GoalId = std::array<uint8_t, 16>;

  /// Configuration for an action server or client.
  struct ActionConfig {
    std::string action; ///< ROS 2 action name, e.g. "/fibonacci".
    /// Base DDS action type, e.g. "example_interfaces::action::dds_::Fibonacci".
    std::string type_name;
    /// Priority band inherited by ALL of the action's underlying endpoints:
    /// the send_goal/cancel_goal/get_result service endpoints and the
    /// feedback/status topic endpoints (a ROS action server is ~8 endpoints,
    /// a client ~7 - far more than the default dedicated-port ration of
    /// Config::max_prioritized_endpoint_ports, so most of a banded action's
    /// endpoints will use the shared port; readers there get deferred banded
    /// dispatch. Raise the cap if you want dedicated ports for a whole
    /// action.) Native actions inherit it on their ~3 endpoints likewise.
    espp::QosBand band{espp::QosBand::Normal};
    /// Optional DSCP code point for the endpoints' dedicated sockets.
    std::optional<espp::Dscp> dscp{};
    /// Client only (ROS 2 protocol): how long the send_goal and cancel_goal
    /// requests may wait for their reply (see ServiceConfig::request_timeout;
    /// 0 = never). The get_result request is never timed out this way: it
    /// waits for the whole goal, however long that runs, and is released by
    /// the server's result (or its result_timeout retirement) and by stop().
    std::chrono::milliseconds request_timeout{std::chrono::seconds { 30 }};
    /// Server only: goals the server may hold at once - executing, or accepted
    /// and waiting for an execute worker (see execute_workers); one more is
    /// rejected before on_goal, with a warning. A goal id the server already
    /// holds is rejected too. 0 = unlimited.
    std::size_t max_goals_in_flight{8};
    /// Server only: the execute workers, a small task pool owned by the action
    /// server (created with it, so its stacks are allocated once, not per
    /// goal). Accepted goals run on them in acceptance order at the action's
    /// band; a goal waits (status ACCEPTED) while every worker is busy, so
    /// raise this for goals that must run concurrently. 0 is taken as 1.
    std::size_t execute_workers{1};
    /// Server only: the execute workers' task configuration - stack size (the
    /// execute callback runs on it), priority, core id. An empty name is
    /// replaced by one derived from the action.
    espp::Task::BaseConfig execute_task{
        .name = "",
        .stack_size_bytes = 4096,
        .priority = 5,
    };
    /// Server only: how long a finished goal stays known after it terminated
    /// - for its get_result (also a late or repeated one) and for a cancel to
    /// be answered ERROR_GOAL_TERMINATED - before it is retired; retirement
    /// happens when the next goal request comes in. 0 = retire a goal as soon
    /// as its result has been delivered (a result nobody fetches then stays).
    std::chrono::milliseconds result_timeout{std::chrono::seconds { 60 }};
    /// Server only (ROS 2 protocol): the complete CDR-encapsulated
    /// GetResult_Response ({status: UNKNOWN, result: a default Result}) sent to
    /// a client asking for the result of a goal this server does not know -
    /// never accepted, or already retired. A ROS 2 client expects a
    /// well-formed Result there; the typed espp::ActionServer fills this in.
    /// Empty (the byte-level default) sends status UNKNOWN with no result
    /// body, which only parses for an empty Result type.
    std::vector<uint8_t> unknown_goal_response{};
  };

  /// Server-side handle to a running goal, passed to the execute callback (which
  /// runs on one of the server's execute workers, see ActionConfig). Publish
  /// feedback and terminate the goal through it.
  class ActionGoalHandle {
  public:
    const GoalId &goal_id() const;
    /// The CDR-encapsulated goal payload.
    std::span<const uint8_t> goal() const;
    /// Publish a CDR-encapsulated feedback message for this goal.
    void publish_feedback(std::span<const uint8_t> feedback) const;
    /// Terminate the goal SUCCEEDED/ABORTED/CANCELED with a CDR result payload.
    /// The result body is spliced behind the response's status field at CDR
    /// offset 4, which is byte-exact only for a Result whose fields are at most
    /// 4-byte aligned (see rtps/rpc/action_types.hpp); a Result with int64 /
    /// float64 fields must go through terminate_with_response() (what the typed
    /// espp::ActionServer does).
    void succeed(std::span<const uint8_t> result) const;
    void abort(std::span<const uint8_t> result) const;
    void canceled(std::span<const uint8_t> result) const;
    /// Terminate the goal with a pre-built, CDR-encapsulated GetResult_Response
    /// ({status, result} serialized as ONE message, so every field of the
    /// result is aligned relative to the response). `status` (a GoalStatus
    /// value: SUCCEEDED 4, CANCELED 5, ABORTED 6) drives the status topic; the
    /// response is sent verbatim to get_result.
    void terminate_with_response(int8_t status, std::span<const uint8_t> get_result_response) const;
    /// True if a cancel has been requested for this goal.
    bool is_canceling() const;

  private:
    friend class RtpsParticipant;
    struct State;
    explicit ActionGoalHandle(std::shared_ptr<State> state)
        : state_(std::move(state)) {}
    void terminate(int status_value, std::span<const uint8_t> result) const;
    std::shared_ptr<State> state_;
  };

  /// Called when a goal arrives; return true to accept, false to reject.
  using action_goal_callback_t =
      std::function<bool(const GoalId &goal_id, std::span<const uint8_t> goal)>;
  /// Called (on one of the server's execute workers) to run an accepted goal
  /// to completion.
  using action_execute_callback_t = std::function<void(ActionGoalHandle handle)>;
  /// Called when a cancel is requested for a goal; return true to accept.
  using action_cancel_callback_t = std::function<bool(const GoalId &goal_id)>;

  /// Add an action server. on_goal decides acceptance; execute runs each accepted
  /// goal on an execute worker; on_cancel (optional) accepts/rejects cancellations.
  /// \return True on success (false when not started or endpoint creation fails).
  bool add_action_server(const ActionConfig &config, action_goal_callback_t on_goal,
                         action_execute_callback_t execute,
                         action_cancel_callback_t on_cancel = nullptr);

  /// Client handle for calling an action. Obtain from add_action_client().
  class ActionClient {
  public:
    /// CDR-encapsulated feedback for an in-progress goal.
    using feedback_callback_t = std::function<void(std::span<const uint8_t> feedback)>;
    /// Terminal result: the GoalStatus value + the CDR-encapsulated result.
    using result_callback_t = std::function<void(int8_t status, std::span<const uint8_t> result)>;

    ~ActionClient();
    ActionClient(const ActionClient &) = delete;
    ActionClient &operator=(const ActionClient &) = delete;

    /// Number of action servers matched to this client right now: the servers
    /// matched to the send_goal, get_result and cancel_goal services and the
    /// feedback writers matched to the client's feedback reader, whichever is
    /// fewest. 0 until discovery has run.
    std::size_t server_count() const;

    /// Block until an action server is matched on all three services and its
    /// feedback writer is matched to this client's feedback reader, like
    /// rclcpp_action's wait_for_action_server() (rcl_action_server_is_available()
    /// requires the feedback publisher too). \return True once matched, false on
    /// timeout. Do not call from within an engine callback.
    bool wait_for_server(std::chrono::milliseconds timeout) const;

    /// Send a goal. on_feedback is invoked for each feedback message; on_result
    /// once when the goal terminates (or is rejected, with an empty result).
    /// Feedback and result travel on different endpoints, which are not
    /// ordered with each other: a feedback message handled after the goal's
    /// result is dropped (as rclcpp_action drops it), so feedback published
    /// just before the server terminates the goal may not be seen.
    /// Refused while no server is matched (see ServiceClient::call_async): use
    /// wait_for_server() first.
    /// \return The generated goal id, or std::nullopt on failure.
    std::optional<GoalId> send_goal(std::span<const uint8_t> goal, feedback_callback_t on_feedback,
                                    result_callback_t on_result);
    /// The complete CDR-encapsulated GetResult_Response ({status, result} as
    /// one message), or an empty span when the goal was rejected / the
    /// response could not be read.
    using result_response_callback_t =
        std::function<void(std::span<const uint8_t> get_result_response)>;
    /// send_goal() delivering the raw GetResult_Response instead of a spliced
    /// result: the way to read a Result with int64 / float64 fields correctly
    /// (see ActionGoalHandle::terminate_with_response()); the typed
    /// espp::ActionClient uses it.
    std::optional<GoalId> send_goal_raw(std::span<const uint8_t> goal,
                                        feedback_callback_t on_feedback,
                                        result_response_callback_t on_response);
    /// The server's answer to a cancel request (action_msgs/srv/CancelGoal):
    /// return_code 0 ERROR_NONE, 1 ERROR_REJECTED, 2 ERROR_UNKNOWN_GOAL_ID,
    /// 3 ERROR_GOAL_TERMINATED, and how many goals are now canceling.
    using cancel_callback_t = std::function<void(int8_t return_code, std::size_t goals_canceling)>;
    /// Request cancellation of a previously sent goal; on_response (optional)
    /// receives the server's verdict. A zero goal id asks for every goal.
    /// \return True if the request was queued.
    bool cancel_goal(const GoalId &goal_id, cancel_callback_t on_response = nullptr);

  private:
    friend class RtpsParticipant;
    struct Impl;
    explicit ActionClient(std::unique_ptr<Impl> impl);
    std::optional<GoalId> send_goal_impl(std::span<const uint8_t> goal,
                                         feedback_callback_t on_feedback,
                                         result_callback_t on_result,
                                         result_response_callback_t on_response);
    std::unique_ptr<Impl> impl_;
  };

  /// Add an action client. \return A handle, or nullptr on failure.
  std::shared_ptr<ActionClient> add_action_client(const ActionConfig &config);

  // ---------------------------------------------------------------------------
  // Native services (espp<->espp): a lean request/reply that trades ROS 2
  // interop for simplicity. Correlation is a 20-byte in-band header (no inline
  // QoS, no rq/rr mangling), riding plain reliable pub/sub on es_rq/es_rr topics.
  // Same client ergonomics as the ROS services (sync / callback / future). NOT
  // interoperable with ROS 2 - use add_service_* for that. See RMI_AMI_DESIGN.md.
  // ---------------------------------------------------------------------------

  /// Client handle for a native service (see add_native_service_client()).
  class NativeServiceClient {
  public:
    using reply_callback_t = std::function<void(std::span<const uint8_t> reply)>;
    ~NativeServiceClient();
    NativeServiceClient(const NativeServiceClient &) = delete;
    NativeServiceClient &operator=(const NativeServiceClient &) = delete;

    /// Send a request; invoke on_reply when the correlated reply arrives.
    bool call_async(std::span<const uint8_t> request, reply_callback_t on_reply);
    /// As above, also told when the request is given up on (see
    /// ServiceClient::abandon_callback_t).
    using abandon_callback_t = std::function<void()>;
    bool call_async(std::span<const uint8_t> request, reply_callback_t on_reply,
                    abandon_callback_t on_abandon);
    /// Requests sent and not yet answered (see ServiceClient::pending_count()).
    std::size_t pending_count() const;
    /// Send a request and block for the reply (std::nullopt on timeout/failure).
    std::optional<std::vector<uint8_t>> call(std::span<const uint8_t> request,
                                             std::chrono::milliseconds timeout);
    /// Send a request and return a future for the reply.
    std::future<std::optional<std::vector<uint8_t>>> call_future(std::span<const uint8_t> request);

  private:
    friend class RtpsParticipant;
    struct Impl;
    explicit NativeServiceClient(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
  };

  /// Add a native (espp<->espp) service server. \return True on success.
  bool add_native_service_server(const ServiceConfig &config, service_handler_t handler);
  /// Add a native (espp<->espp) service client. \return A handle, or nullptr.
  std::shared_ptr<NativeServiceClient> add_native_service_client(const ServiceConfig &config);

  // ---------------------------------------------------------------------------
  // Native actions (espp<->espp): a lean AMI - one native request/reply
  // (send_goal -> {accepted, goal_handle}) + one feedback topic carrying the
  // terminal result. ~3 endpoints vs the ROS action's ~10. NOT ROS-interoperable.
  // ---------------------------------------------------------------------------

  /// Server-side handle to a running native goal (passed to the execute callback,
  /// which runs on one of the server's execute workers).
  class NativeGoalHandle {
  public:
    uint32_t goal_handle() const;
    std::span<const uint8_t> goal() const;
    void publish_feedback(std::span<const uint8_t> feedback) const;
    void succeed(std::span<const uint8_t> result) const;
    void abort(std::span<const uint8_t> result) const;
    /// Terminate the goal CANCELED (in response to a cancel request).
    void canceled(std::span<const uint8_t> result) const;
    /// True if the client has requested cancellation of this goal (and the
    /// server's on_cancel, if any, accepted it). A long-running execute callback
    /// should poll this and wind down - calling canceled()/abort() - when set.
    bool is_canceling() const;

  private:
    friend class RtpsParticipant;
    struct State;
    explicit NativeGoalHandle(std::shared_ptr<State> state)
        : state_(std::move(state)) {}
    void terminate(uint8_t status, std::span<const uint8_t> result) const;
    std::shared_ptr<State> state_;
  };

  using native_goal_callback_t = std::function<bool(std::span<const uint8_t> goal)>;
  using native_execute_callback_t = std::function<void(NativeGoalHandle handle)>;
  /// Cancel policy: return true to accept a cancel request for the goal_handle
  /// (the execute callback then observes is_canceling()). Default (nullptr)
  /// accepts every cancel.
  using native_cancel_callback_t = std::function<bool(uint32_t goal_handle)>;

  /// Add a native action server. on_goal accepts/rejects; execute runs each
  /// accepted goal on an execute worker; on_cancel (optional) gates cancel requests.
  /// \return True on success.
  bool add_native_action_server(const ActionConfig &config, native_goal_callback_t on_goal,
                                native_execute_callback_t execute,
                                native_cancel_callback_t on_cancel = nullptr);

  /// Client handle for a native action.
  class NativeActionClient {
  public:
    using feedback_callback_t = std::function<void(std::span<const uint8_t> feedback)>;
    /// Terminal result: the NativeGoalStatus value + the CDR result payload.
    using result_callback_t = std::function<void(uint8_t status, std::span<const uint8_t> result)>;
    /// Invoked once when the server accepts the goal, with the server-assigned
    /// goal_handle - keep it to cancel_goal() the goal later.
    using accepted_callback_t = std::function<void(uint32_t goal_handle)>;

    ~NativeActionClient();
    NativeActionClient(const NativeActionClient &) = delete;
    NativeActionClient &operator=(const NativeActionClient &) = delete;

    /// Send a goal; on_feedback per feedback message, on_result once at the end,
    /// on_accepted (optional) with the assigned goal_handle when accepted.
    /// \return True if the goal was queued.
    bool send_goal(std::span<const uint8_t> goal, feedback_callback_t on_feedback,
                   result_callback_t on_result, accepted_callback_t on_accepted = nullptr);

    /// Request cancellation of a previously accepted goal by its goal_handle
    /// (from on_accepted). \return True if the cancel request was queued.
    bool cancel_goal(uint32_t goal_handle);

  private:
    friend class RtpsParticipant;
    struct Impl;
    explicit NativeActionClient(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
  };

  /// Add a native action client. \return A handle, or nullptr.
  std::shared_ptr<NativeActionClient> add_native_action_client(const ActionConfig &config);
#endif // RTPS_WITH_RPC

protected:
  /// Deferred banded dispatch for a banded endpoint that did NOT get a
  /// dedicated port (ration exhausted or dedicated ports disabled): instead of
  /// running the user callback inline on the shared-port receive worker, each
  /// delivery is queued (bounded) and drained by a single in-flight job
  /// re-submitted to the transport's worker pool at `band` - one delivery per
  /// job, mirroring the reactor's one-shot pattern - preserving per-endpoint
  /// ordering while letting the pool schedule it against other bands. When
  /// disabled (the default path and dedicated-port endpoints), run() executes
  /// the delivery inline, exactly as before.
  struct DeferredDispatch {
    bool enabled{false};
    espp::QosBand band{espp::QosBand::Normal};
    rtps::EsppTransport *transport{nullptr};
    std::mutex mutex;                        ///< guards queue / flags / dropped
    std::deque<std::function<void()>> queue; ///< pending deliveries (bounded)
    bool in_flight{false};                   ///< a drain job is queued, parked or running
    bool closed{false};                      ///< close() ran: drop queue, refuse new work
    bool delivering{false};                  ///< a delivery callback is executing right now
    std::condition_variable drain_done;      ///< signalled when a delivery finishes (close() waits)
    std::size_t dropped{0};                  ///< deliveries dropped (queue full)
    /// Pending-delivery bound per endpoint: beyond it the NEWEST delivery is
    /// dropped (with a warning), so a stalled callback cannot queue without
    /// limit beyond the pool's own bounds.
    static constexpr std::size_t max_queued = 32;

    /// Run `delivery` inline (when not enabled) or enqueue it and arm the
    /// single drain job at `band`. `owner` is the shared context this
    /// dispatcher is embedded in: every drain job (and the retry timer)
    /// captures it, so queued work can never outlive the context (the
    /// lifetime model for all deferred work - see close()).
    void run_or_defer(std::function<void()> delivery, std::shared_ptr<void> owner);

    /// Quiesce: drop all queued deliveries, refuse new ones, and withdraw a
    /// drain job the transport has parked (EsppTransport::cancelGuaranteed).
    /// MUST be called before the owning context's references are released and
    /// before its engine endpoints are deleted; the at-most-one in-flight
    /// delivery finishes against memory kept alive by its shared owner capture.
    void close();

  private:
    /// Submit the single drain job (in_flight must already be true) through
    /// the transport's guaranteed drain: a full pool parks it and the
    /// transport's one retry task resubmits it, so this dispatcher needs no
    /// timer of its own.
    void arm(std::shared_ptr<void> owner);
    void drain(std::shared_ptr<void> owner); ///< one delivery, then re-arm if queued
  };

  /// Per-reader context bridging the engine's C function-pointer callback to
  /// the std::function callback; heap-allocated so its address stays stable
  /// for the lifetime of the reader.
  struct ReaderContext : std::enable_shared_from_this<ReaderContext> {
    RtpsParticipant *self{nullptr};
    sample_callback_t on_sample{nullptr};
    std::mutex buffer_mutex;
    std::vector<uint8_t> buffer;
    DeferredDispatch deferred;     ///< banded shared-port readers only
    std::string topic;             ///< for rollback of partially-built composites
    rtps::Reader *reader{nullptr}; ///< engine endpoint (for rollback deletion)
  };

  static void reader_trampoline(void *arg, const rtps::ReaderCacheChange &change);
  static void publisher_matched_trampoline(void *arg);
  static void subscriber_matched_trampoline(void *arg);

#ifdef RTPS_WITH_RPC
  /// Per-server bridge from the engine request-reader callback to the user
  /// handler + reply writer. Heap-allocated for a stable address; defined in the
  /// .cpp so engine types stay out of this header.
  struct ServiceServerContext;
  static void service_request_trampoline(void *arg, const rtps::ReaderCacheChange &change);
  static void service_reply_trampoline(void *arg, const rtps::ReaderCacheChange &change);

  /// Composite (action) transaction support: the internal add_* variants
  /// return the exact handle they created, and the remove_* helpers remove
  /// exactly that handle - so a failed composite rolls back only what THIS
  /// invocation built (never a concurrently added endpoint), and calling a
  /// composite twice cannot delete the first instance's endpoints. Each
  /// removal closes the handle's deferred dispatcher before deleting its
  /// engine endpoints (the deferred-work lifetime discipline).
  struct NativeServiceServerContext;
  std::shared_ptr<ServiceServerContext>
  add_service_server_deferred_internal(const ServiceConfig &config,
                                       service_deferred_handler_t handler);
  std::shared_ptr<NativeServiceServerContext>
  add_native_service_server_internal(const ServiceConfig &config, service_handler_t handler);
  /// Removal invariant (all remove_* helpers): ENGINE deletion first, facade
  /// state (registry entry, deferred close, handle fields) mutated only after
  /// the deletion is CONFIRMED. A failed deletion leaves every remaining
  /// handle - and the still-live callbacks/dispatchers they anchor - intact
  /// for retry; partial progress is recorded by nulling/clearing the already
  /// deleted endpoint's field so a retry resumes where it left off.
  bool remove_service_server(const std::shared_ptr<ServiceServerContext> &server);
  bool remove_service_client(const std::shared_ptr<ServiceClient> &client);
  bool remove_native_service_server(const std::shared_ptr<NativeServiceServerContext> &server);
  bool remove_native_service_client(const std::shared_ptr<NativeServiceClient> &client);
#endif // RTPS_WITH_RPC

  /// Resolve Config::interface_address / interface_netmask into the local
  /// address and the prefix length of its network (auto-detecting on the host).
  bool resolve_interface(const std::string &address, const std::string &netmask,
                         std::array<uint8_t, 4> &ip_bytes, uint8_t &prefix_length) const;
  /// set_interface_address(), run by Domain::changeLocalAddress() right after
  /// the move (so no other move interleaves) and under its engine operation
  /// (so stop() cannot free the clients' endpoints meanwhile): every RPC
  /// client correlates with the new identity from now on, and its calls in
  /// flight are detached in the same hold of its mutex, so a concurrent send
  /// either precedes the move (and is given up) or carries the new identity.
  /// Returns what finishes the detached calls (on_abandon, a woken call()),
  /// which the caller runs once nothing is held: it may run user code.
  std::function<void()> adopt_new_identity();
#if defined(ESP_PLATFORM)
  /// Config::follow_interface_address_changes: the IP event handler
  /// registered by start() and unregistered by stop().
  static void ip_event_handler(void *arg, const char *base, int32_t id, void *data);
  void *ip_event_handler_instance_{nullptr};
  /// The esp_netif_t that had interface_address at start(): the one whose
  /// GOT_IP events are followed.
  void *followed_netif_{nullptr};
  /// The followed netif's latest address (under mutex_), and whether a
  /// follow_interface() run is queued or running.
  std::string follow_address_;
  std::string follow_netmask_;
  uint8_t follow_prefix_length_{0};
  bool follow_scheduled_{false};
  /// On the RTPS worker pool: moves to follow_address_ until the participant
  /// is there, on a network of follow_prefix_length_.
  void follow_interface();
#endif
  /// The prefix length the participant's network has now (from start(), then
  /// each move; under mutex_): with interface_address, what a followed
  /// address change is compared with.
  uint8_t interface_prefix_length_{24}; // rtps::DEFAULT_SUBNET_PREFIX_LENGTH until start()

  /// Rollback helpers for partially-built composite endpoints (services /
  /// actions): remove a previously added writer/reader so a failed composite
  /// leaves no announced endpoint and no consumed dedicated-port ration slot
  /// behind. Both lock mutex_ internally - callers must NOT hold it.
  bool remove_writer(const std::string &topic);
  bool remove_reader(const std::string &topic);

  Config config_;
  std::atomic<bool> started_{false};
  mutable std::mutex mutex_; ///< guards domain_/participant_/writers_/reader_contexts_
  std::unique_ptr<rtps::Domain> domain_;
  rtps::Participant *participant_{nullptr};
  std::unordered_map<std::string, rtps::Writer *> writers_;
  /// shared_ptr (not unique_ptr): deferred deliveries and drain jobs capture
  /// the context, so it stays alive until the last queued job releases it
  /// even if it is removed/rolled back first (see DeferredDispatch).
  std::vector<std::shared_ptr<ReaderContext>> reader_contexts_;

  // Active engine operations: removal/quiesce sequences that must dereference
  // domain_/participant_ OUTSIDE mutex_ (their deferred close() waits for an
  // in-flight user callback that may take mutex_, so they cannot hold it).
  // begin_engine_op() registers such an operation under mutex_ (failing once
  // teardown has begun); stop() waits for the count to reach zero BEFORE
  // stopping/destroying the engine, so those unlocked phases can never race
  // domain teardown into a use-after-free. The cv waits on mutex_ (and
  // releases it while waiting, so an operation's callback can still take it).
  int active_engine_ops_{0};
  std::condition_variable engine_ops_cv_;
  bool stopping_{false}; ///< set in stop() phase 1 (under mutex_): no new ops
  bool begin_engine_op();
  void end_engine_op();
  /// RAII for begin/end_engine_op(); use after a successful begin.
  struct EngineOpGuard {
    explicit EngineOpGuard(RtpsParticipant &p)
        : p_(p) {}
    ~EngineOpGuard() { p_.end_engine_op(); }
    RtpsParticipant &p_;
  };

  // Endpoints whose deletion failed during a creation-time rollback (e.g. the
  // SEDP dispose could not be sent, so Domain::deleteWriter/deleteReader
  // returned false and the endpoint stayed registered with its dedicated port).
  // Retained (not dropped) so stop() can retry the deletion instead of leaking
  // an untracked endpoint. Guarded by mutex_.
  std::vector<rtps::Writer *> orphaned_writers_;
  std::vector<rtps::Reader *> orphaned_readers_;
  // Delete an endpoint during a rollback; on failure retain it in the orphan
  // list above. Called with mutex_ held.
  void rollback_delete_writer(rtps::Writer *writer);
  void rollback_delete_reader(rtps::Reader *reader);

  // Shared liveness token for async RPC reply paths. A deferred service responder
  // (which user code may hold and fulfill arbitrarily long after the request)
  // checks `alive` under this mutex before writing through its engine reply
  // writer; stop() flips it false under the same mutex before destroying the
  // domain, so a reply that races shutdown safely no-ops instead of using a
  // freed writer. A shared_ptr so it outlives the participant - a late reply
  // then sees `alive == false` and never dereferences freed state.
  struct Liveness {
    std::mutex m;
    bool alive{true};
  };
  std::shared_ptr<Liveness> live_;
#ifdef RTPS_WITH_RPC
  // shared_ptr (not unique_ptr) so an incomplete ServiceServerContext can be held
  // here: shared_ptr's destructor is type-erased, so the member vector needs no
  // complete type at the participant's construction/destruction point (the
  // context is defined in the .cpp). All the other RPC context containers below
  // follow the same rule.
  std::vector<std::shared_ptr<ServiceServerContext>> service_servers_;
  std::vector<std::shared_ptr<ServiceClient>> service_clients_;
  /// Service replies held until their requester's reply reader is matched and
  /// has acknowledged the reply writer (see Config::service_reply_match_timeout
  /// and ServiceResponder::reply()): the servers holding one. A match flushes
  /// the acknowledged ones at once (the engine's subscriber-matched callback);
  /// a timer polls for the acknowledgement and enforces the deadline. The timer
  /// is created at start() with the participant's other tasks and kept until
  /// stop(): a task created while traffic is served is the one whose creation
  /// fails, and on ESP the thread constructor's exception then takes the device
  /// down (the QEMU soak did that with one timer per hold, and again with one
  /// created by the first hold once less internal RAM was free).
  std::mutex held_replies_mutex_;
  std::vector<std::weak_ptr<ServiceServerContext>> servers_with_held_replies_;
  std::unique_ptr<espp::Timer> held_replies_timer_;
  /// Create held_replies_timer_ (RPC builds; from start(), or as the fallback
  /// in note_held_reply() when that failed). held_replies_mutex_ held. False
  /// when the timer could not be started: replies are then written at once.
  bool start_held_reply_timer_locked();
  /// List the server and make sure the deadline timer runs. False when the
  /// timer could not be created (no memory for its task): the caller must
  /// not hold the reply, there would be nothing to write it at the deadline.
  bool note_held_reply(const std::shared_ptr<ServiceServerContext> &server);
  /// Write every held reply whose reader is now matched (or whose deadline
  /// passed); true while something is still held.
  bool sweep_held_replies();
  void flush_held_replies(); ///< sweep, when anything is held (the match path)

  struct ActionServerContext;
  std::vector<std::shared_ptr<ActionServerContext>> action_servers_;
  std::vector<std::shared_ptr<ActionClient>> action_clients_;

  std::vector<std::shared_ptr<NativeServiceServerContext>> native_service_servers_;
  std::vector<std::shared_ptr<NativeServiceClient>> native_service_clients_;

  struct NativeActionServerContext;
  std::vector<std::shared_ptr<NativeActionServerContext>> native_action_servers_;
  std::vector<std::shared_ptr<NativeActionClient>> native_action_clients_;
#endif // RTPS_WITH_RPC
};

} // namespace espp
