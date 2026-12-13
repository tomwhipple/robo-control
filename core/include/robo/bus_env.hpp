// The bus session and key names from the environment (docs/interfaces.md section 1), the same
// rules as robo/bus/__init__.py. Header-only; needs zenoh-cpp (zenoh-c backend).
#pragma once

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>
#if defined(__linux__)
#include <sys/timex.h>
#endif

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "zenoh.hxx"

namespace robo::bus {

// An adapter listens on this TCP port, on every interface, unless ROBO_ZENOH_LISTEN says otherwise.
constexpr uint16_t ROBO_DEFAULT_PORT = 7447;

inline std::string env_or(const char* name, const std::string& fallback) {
    const char* v = std::getenv(name);
    return v ? std::string(v) : fallback;
}

inline std::string ns() { return env_or("ROBO_NS", "robo"); }

inline std::string robot_key(const std::string& robot_id, const std::string& topic) {
    return ns() + "/robot/" + robot_id + "/" + topic;
}

inline std::string session_key(const std::string& topic) { return ns() + "/session/" + topic; }

// Topics published best effort with congestion control DROP.
inline bool best_effort(const std::string& topic) {
    return topic == "state" || topic == "cmd/intent" || topic == "pose";
}

// Topics that never block their publisher: the best-effort ones, and a robot's map messages (reliable, but
// dropped on congestion; each repairs itself, docs/interfaces.md section 9). Everything else is reliable/BLOCK.
inline bool drop_on_congestion(const std::string& topic) {
    return best_effort(topic) || topic == "map/tiles" || topic == "map/stations" ||
           topic == "map/keyframe" || topic == "map/objects" || topic == "map/trail" || topic == "map/status" ||
           topic == "map/candidates" ||
           topic == "cli/out" || topic == "flight" || topic == "map/camera_view" ||
           // a run's record (docs/interfaces.md section 15): what is dropped stays in the robot's ring
           topic == "rec/events" || topic == "rec/frames" || topic == "rec/run" || topic == "rec/status" ||
           topic.rfind("rec/table/", 0) == 0;
}

// Topics of a robot's own pose and map (docs/interfaces.md section 9); a key is robot_key(id, topic).
inline constexpr const char* TOPIC_POSE = "pose";
inline constexpr const char* TOPIC_MAP_TILES = "map/tiles";
inline constexpr const char* TOPIC_MAP_STATIONS = "map/stations";
inline constexpr const char* TOPIC_MAP_KEYFRAME = "map/keyframe";
inline constexpr const char* TOPIC_MAP_OBJECTS = "map/objects";
inline constexpr const char* TOPIC_MAP_TRAIL = "map/trail";   // the path the robot drove, thinned (reliable, dropped on congestion; answers a query)
// The robot's mapper, driven from the console (docs/interfaces.md section 10): commands in (reliable, never dropped),
// the status out (reliable, dropped on congestion).
inline constexpr const char* TOPIC_MAP_COMMAND = "map/command";
inline constexpr const char* TOPIC_MAP_STATUS = "map/status";
// The explore director (docs/interfaces.md section 11): the mapper offers its candidates (reliable, dropped on
// congestion: a lost offer costs a fallback to its own choice, never a stalled mapper) and the director's choice comes
// back (reliable, never dropped).
inline constexpr const char* TOPIC_MAP_CANDIDATES = "map/candidates";
inline constexpr const char* TOPIC_MAP_CHOICE = "map/choice";
// A robot's own text command line (docs/interfaces.md section 12): lines in from the human holding control (reliable,
// never dropped), the robot's lines out (reliable, dropped on congestion: the robot's text never stalls its adapter).
inline constexpr const char* TOPIC_CLI_IN = "cli/in";
inline constexpr const char* TOPIC_CLI_OUT = "cli/out";
// A robot's flight records (docs/interfaces.md section 13): each raw datagram as its adapter received it (reliable,
// dropped on congestion: a record never stalls the adapter).
inline constexpr const char* TOPIC_FLIGHT = "flight";
// What a robot believes it sees in a camera frame (docs/interfaces.md section 14): about 4 a second (reliable, dropped on
// congestion: the next one replaces it).
inline constexpr const char* TOPIC_MAP_CAMERA_VIEW = "map/camera_view";
// A run's record (docs/interfaces.md section 15): the robot's event records, the frames its fusion took, its tables
// (rec_table_topic), its runs' start and end, what its ring holds (all reliable, dropped on congestion: what is
// dropped stays in the ring), and the query a subscriber asks the ring with (RecordRequest -> RecordReply).
inline constexpr const char* TOPIC_REC_EVENTS = "rec/events";
inline constexpr const char* TOPIC_REC_FRAMES = "rec/frames";
inline constexpr const char* TOPIC_REC_TABLE_PREFIX = "rec/table/";
inline constexpr const char* TOPIC_REC_RUN = "rec/run";
inline constexpr const char* TOPIC_REC_STATUS = "rec/status";
inline constexpr const char* TOPIC_REC_REPLAY = "rec/replay";
// The logger's: a gap in the session's record it could not fill (RecordHole); a key is session_key(topic).
inline constexpr const char* TOPIC_SESSION_HOLE = "hole";

// rec/table/<name>: rows of one of the robot's tables ("odom", "explore-trace").
inline std::string rec_table_topic(const std::string& name) { return std::string(TOPIC_REC_TABLE_PREFIX) + name; }

// True only when this host's clock is known to be synchronised. Linux: the kernel's NTP flag, which
// chrony and systemd-timesyncd both keep (adjtimex with no modes only reads it; cheap enough to call per
// message). Elsewhere, or if the kernel will not say: systemd-timesyncd's marker file, else false.
inline bool clock_synced() {
#if defined(__linux__)
    struct timex tx {};
    int rc = ::adjtimex(&tx);
    if (rc >= 0) return rc != TIME_ERROR;
#endif
    struct stat st {};
    return ::stat("/run/systemd/timesync/synchronized", &st) == 0;
}

inline uint64_t now_ns() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::system_clock::now().time_since_epoch())
                                     .count());
}

inline std::string json_string(const std::string& s) {
    std::string out = "\"";
    for (char c : s) {
        if (c == '"' || c == '\\') out += '\\';
        out += c;
    }
    return out + "\"";
}

inline std::string json_endpoints(const std::string& csv) {
    std::string out = "[";
    size_t start = 0;
    bool first = true;
    while (start <= csv.size()) {
        size_t comma = csv.find(',', start);
        if (comma == std::string::npos) comma = csv.size();
        std::string ep = csv.substr(start, comma - start);
        if (!ep.empty()) {
            out += (first ? "" : ",") + json_string(ep);
            first = false;
        }
        start = comma + 1;
    }
    return out + "]";
}

inline std::vector<std::string> split_endpoints(const std::string& csv) {
    std::vector<std::string> out;
    size_t start = 0;
    while (start <= csv.size()) {
        size_t comma = csv.find(',', start);
        if (comma == std::string::npos) comma = csv.size();
        if (comma > start) out.push_back(csv.substr(start, comma - start));
        start = comma + 1;
    }
    return out;
}

inline std::string any_address_endpoint(uint16_t port) { return "tcp/[::]:" + std::to_string(port); }

// What an adapter listens on: ROBO_ZENOH_LISTEN when set, else every interface on the default port.
inline std::string adapter_listen(const char* env_listen) {
    if (env_listen && *env_listen) return env_listen;
    return any_address_endpoint(ROBO_DEFAULT_PORT);
}

// config_from_env with the listen endpoints given (comma-separated; empty = Zenoh's default).
inline zenoh::Config config_with_listen(const std::string& listen) {
    zenoh::Config cfg = zenoh::Config::create_default();
    cfg.insert_json5("mode", json_string(env_or("ROBO_ZENOH_MODE", "peer")));
    if (!listen.empty()) cfg.insert_json5("listen/endpoints", json_endpoints(listen));
    const std::string connect = env_or("ROBO_ZENOH_CONNECT", "");
    if (!connect.empty()) cfg.insert_json5("connect/endpoints", json_endpoints(connect));
    if (env_or("ROBO_ZENOH_SCOUTING", "1") == "0") {
        cfg.insert_json5("scouting/multicast/enabled", "false");
    }
    return cfg;
}

inline zenoh::Config config_from_env() { return config_with_listen(env_or("ROBO_ZENOH_LISTEN", "")); }

inline zenoh::Session open_session_from_env() {
    return zenoh::Session::open(config_from_env());
}

// A free TCP port on every interface, or 0. Another process may take it before Zenoh binds it.
inline uint16_t pick_free_port() {
    const int fd = ::socket(AF_INET6, SOCK_STREAM, 0);
    if (fd < 0) return 0;
    sockaddr_in6 a{};
    a.sin6_family = AF_INET6;
    a.sin6_addr = in6addr_any;
    socklen_t len = sizeof a;
    uint16_t port = 0;
    if (::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0 &&
        ::getsockname(fd, reinterpret_cast<sockaddr*>(&a), &len) == 0) {
        port = ntohs(a.sin6_port);
    }
    ::close(fd);
    return port;
}

struct AdapterSession {
    zenoh::Session session;
    std::string listen;   // comma-separated endpoints it listens on
};

// An adapter's session (docs/interfaces.md section 1): it listens on ROBO_ZENOH_LISTEN, else on
// tcp/[::]:ROBO_DEFAULT_PORT. If that port is taken (another adapter on this machine), it warns on
// stderr and listens on a free port instead; multicast scouting still finds it.
inline AdapterSession open_adapter_session() {
    const char* env_listen = std::getenv("ROBO_ZENOH_LISTEN");
    const std::string listen = adapter_listen(env_listen);
    if (env_listen && *env_listen) return {zenoh::Session::open(config_with_listen(listen)), listen};
    try {
        return {zenoh::Session::open(config_with_listen(listen)), listen};
    } catch (const std::exception& e) {
        std::fprintf(stderr,
                     "warning: cannot listen on %s (%s); is another adapter running on this machine? "
                     "Listening on a free port instead: consoles must find this one on the local "
                     "network or by its Info endpoints.\n",
                     listen.c_str(), e.what());
    }
    for (int attempt = 0;; ++attempt) {
        const std::string fallback = any_address_endpoint(pick_free_port());
        try {
            return {zenoh::Session::open(config_with_listen(fallback)), fallback};
        } catch (const std::exception&) {
            if (attempt == 4) throw;
        }
    }
}

// The host part of "proto/host:port" without IPv6 brackets, and the port; false if it has neither.
inline bool split_endpoint(const std::string& ep, std::string& proto, std::string& host, std::string& port) {
    const size_t slash = ep.find('/');
    if (slash == std::string::npos) return false;
    proto = ep.substr(0, slash);
    std::string rest = ep.substr(slash + 1);
    rest = rest.substr(0, rest.find_first_of("?#"));
    const size_t colon = rest.rfind(':');
    if (colon == std::string::npos || colon + 1 == rest.size()) return false;
    host = rest.substr(0, colon);
    port = rest.substr(colon + 1);
    if (host.size() >= 2 && host.front() == '[' && host.back() == ']') host = host.substr(1, host.size() - 2);
    return true;
}

// Where peers can reach the endpoints listened on: an any-address endpoint becomes one per address
// (loopback when there are none); concrete endpoints are kept as they are.
inline std::vector<std::string> advertised_endpoints(const std::string& listen_csv,
                                                     const std::vector<std::string>& addresses) {
    std::vector<std::string> out;
    auto add = [&](const std::string& e) {
        for (const auto& o : out) {
            if (o == e) return;
        }
        out.push_back(e);
    };
    for (const auto& ep : split_endpoints(listen_csv)) {
        std::string proto, host, port;
        if (split_endpoint(ep, proto, host, port) && (host == "::" || host == "0.0.0.0" || host.empty())) {
            if (addresses.empty()) add(proto + "/127.0.0.1:" + port);
            for (const auto& a : addresses) add(proto + "/" + a + ":" + port);
        } else {
            add(ep);
        }
    }
    return out;
}

// This machine's non-loopback IPv4 addresses, interfaces that are up only.
inline std::vector<std::string> local_ipv4_addresses() {
    std::vector<std::string> out;
    ifaddrs* list = nullptr;
    if (::getifaddrs(&list) != 0) return out;
    for (ifaddrs* i = list; i; i = i->ifa_next) {
        if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET) continue;
        if (!(i->ifa_flags & IFF_UP) || (i->ifa_flags & IFF_LOOPBACK)) continue;
        char buf[INET_ADDRSTRLEN] = {};
        const auto* sin = reinterpret_cast<const sockaddr_in*>(i->ifa_addr);
        if (::inet_ntop(AF_INET, &sin->sin_addr, buf, sizeof buf)) {
            std::string a = buf;
            bool seen = false;
            for (const auto& o : out) seen = seen || o == a;
            if (!seen) out.push_back(a);
        }
    }
    ::freeifaddrs(list);
    return out;
}

inline std::string host_name() {
    char buf[256] = {};
    if (::gethostname(buf, sizeof buf - 1) != 0) return "";
    return buf;
}

inline zenoh::Session::PublisherOptions publisher_options(const std::string& topic) {
    auto opts = zenoh::Session::PublisherOptions::create_default();
    const bool be = best_effort(topic);
    opts.congestion_control =
        drop_on_congestion(topic) ? Z_CONGESTION_CONTROL_DROP : Z_CONGESTION_CONTROL_BLOCK;
#if defined(Z_FEATURE_UNSTABLE_API)
    opts.reliability = be ? Z_RELIABILITY_BEST_EFFORT : Z_RELIABILITY_RELIABLE;
#endif
    return opts;
}

// A publisher for <ns>/robot/<id>/<topic> with the topic's QoS.
inline zenoh::Publisher declare_robot_publisher(const zenoh::Session& session,
                                                const std::string& robot_id,
                                                const std::string& topic) {
    return session.declare_publisher(zenoh::KeyExpr(robot_key(robot_id, topic)),
                                     publisher_options(topic));
}

}  // namespace robo::bus
