// The bus session and key names from the environment (docs/interfaces.md section 1), the same
// rules as robo/bus/__init__.py. Header-only; needs zenoh-cpp (zenoh-c backend).
#pragma once

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <string>

#include <sys/stat.h>

#include "zenoh.hxx"

namespace robo::bus {

inline std::string env_or(const char* name, const std::string& fallback) {
    const char* v = std::getenv(name);
    return v ? std::string(v) : fallback;
}

inline std::string ns() { return env_or("ROBO_NS", "robo"); }

inline std::string robot_key(const std::string& robot_id, const std::string& topic) {
    return ns() + "/robot/" + robot_id + "/" + topic;
}

inline std::string session_key(const std::string& topic) { return ns() + "/session/" + topic; }

// Topics published best effort with congestion control DROP; everything else is reliable/BLOCK.
inline bool best_effort(const std::string& topic) {
    return topic == "state" || topic == "cmd/intent";
}

inline bool clock_synced() {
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

inline zenoh::Config config_from_env() {
    zenoh::Config cfg = zenoh::Config::create_default();
    cfg.insert_json5("mode", json_string(env_or("ROBO_ZENOH_MODE", "peer")));
    const std::string listen = env_or("ROBO_ZENOH_LISTEN", "");
    if (!listen.empty()) cfg.insert_json5("listen/endpoints", json_endpoints(listen));
    const std::string connect = env_or("ROBO_ZENOH_CONNECT", "");
    if (!connect.empty()) cfg.insert_json5("connect/endpoints", json_endpoints(connect));
    if (env_or("ROBO_ZENOH_SCOUTING", "1") == "0") {
        cfg.insert_json5("scouting/multicast/enabled", "false");
        cfg.insert_json5("scouting/gossip/enabled", "false");
    }
    return cfg;
}

inline zenoh::Session open_session_from_env() {
    return zenoh::Session::open(config_from_env());
}

inline zenoh::Session::PublisherOptions publisher_options(const std::string& topic) {
    auto opts = zenoh::Session::PublisherOptions::create_default();
    const bool be = best_effort(topic);
    opts.congestion_control = be ? Z_CONGESTION_CONTROL_DROP : Z_CONGESTION_CONTROL_BLOCK;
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
