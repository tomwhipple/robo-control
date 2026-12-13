// Key names and config from the environment; does not open a session.
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "robo/bus_env.hpp"

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                             \
    do {                                                                        \
        ++g_checks;                                                             \
        if (!(cond)) {                                                          \
            ++g_failures;                                                       \
            std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                       \
    } while (0)

int main() {
    using namespace robo::bus;
    ::unsetenv("ROBO_NS");
    CHECK(ns() == "robo");
    CHECK(robot_key("rover", "info") == "robo/robot/rover/info");
    CHECK(robot_key("rover", "control/state") == "robo/robot/rover/control/state");
    CHECK(session_key("note") == "robo/session/note");
    ::setenv("ROBO_NS", "t42", 1);
    CHECK(robot_key("rover", "cmd/intent") == "t42/robot/rover/cmd/intent");
    CHECK(best_effort("state"));
    CHECK(best_effort("cmd/intent"));
    CHECK(best_effort("pose"));
    CHECK(!best_effort("map/tiles"));
    for (const char* t : {TOPIC_MAP_TILES, TOPIC_MAP_STATIONS, TOPIC_MAP_KEYFRAME, TOPIC_MAP_OBJECTS, TOPIC_MAP_TRAIL, TOPIC_POSE}) {
        CHECK(drop_on_congestion(t));
    }
    ::unsetenv("ROBO_NS");
    CHECK(robot_key("rover", TOPIC_POSE) == "robo/robot/rover/pose");
    CHECK(robot_key("rover", TOPIC_MAP_TILES) == "robo/robot/rover/map/tiles");
    CHECK(robot_key("rover", TOPIC_MAP_STATIONS) == "robo/robot/rover/map/stations");
    CHECK(robot_key("rover", TOPIC_MAP_KEYFRAME) == "robo/robot/rover/map/keyframe");
    CHECK(robot_key("rover", TOPIC_MAP_OBJECTS) == "robo/robot/rover/map/objects");
    CHECK(robot_key("rover", TOPIC_MAP_TRAIL) == "robo/robot/rover/map/trail");
    CHECK(robot_key("rover", TOPIC_MAP_COMMAND) == "robo/robot/rover/map/command");
    CHECK(robot_key("rover", TOPIC_MAP_STATUS) == "robo/robot/rover/map/status");
    CHECK(robot_key("rover", TOPIC_MAP_CANDIDATES) == "robo/robot/rover/map/candidates");
    CHECK(robot_key("rover", TOPIC_MAP_CHOICE) == "robo/robot/rover/map/choice");
    CHECK(drop_on_congestion(TOPIC_MAP_CANDIDATES));
    CHECK(!drop_on_congestion(TOPIC_MAP_CHOICE));  // a choice is never dropped
    CHECK(drop_on_congestion(TOPIC_MAP_STATUS));
    CHECK(!drop_on_congestion(TOPIC_MAP_COMMAND));  // a command is never dropped
    CHECK(!best_effort(TOPIC_MAP_COMMAND));
    CHECK(!best_effort(TOPIC_MAP_STATUS));
    CHECK(robot_key("biped", TOPIC_CLI_IN) == "robo/robot/biped/cli/in");
    CHECK(robot_key("biped", TOPIC_CLI_OUT) == "robo/robot/biped/cli/out");
    CHECK(!drop_on_congestion(TOPIC_CLI_IN));   // a typed line is never dropped
    CHECK(drop_on_congestion(TOPIC_CLI_OUT));   // the robot's text never stalls its adapter
    CHECK(!best_effort(TOPIC_CLI_IN));
    CHECK(!best_effort(TOPIC_CLI_OUT));
    CHECK(robot_key("biped", TOPIC_FLIGHT) == "robo/robot/biped/flight");
    CHECK(drop_on_congestion(TOPIC_FLIGHT));    // a flight record never stalls its adapter
    CHECK(!best_effort(TOPIC_FLIGHT));          // but is reliable: each one lost is a hole in the record
    CHECK(robot_key("rover", TOPIC_MAP_CAMERA_VIEW) == "robo/robot/rover/map/camera_view");
    CHECK(drop_on_congestion(TOPIC_MAP_CAMERA_VIEW));  // a view of one frame is replaced by the next, never blocks the mapper
    CHECK(!best_effort(TOPIC_MAP_CAMERA_VIEW));
    CHECK(robot_key("rover", TOPIC_REC_EVENTS) == "robo/robot/rover/rec/events");
    CHECK(robot_key("rover", TOPIC_REC_FRAMES) == "robo/robot/rover/rec/frames");
    CHECK(robot_key("rover", rec_table_topic("odom")) == "robo/robot/rover/rec/table/odom");
    CHECK(robot_key("rover", TOPIC_REC_RUN) == "robo/robot/rover/rec/run");
    CHECK(robot_key("rover", TOPIC_REC_STATUS) == "robo/robot/rover/rec/status");
    CHECK(robot_key("rover", TOPIC_REC_REPLAY) == "robo/robot/rover/rec/replay");
    CHECK(session_key(TOPIC_SESSION_HOLE) == "robo/session/hole");
    for (const char* t : {TOPIC_REC_EVENTS, TOPIC_REC_FRAMES, TOPIC_REC_RUN, TOPIC_REC_STATUS}) {
        CHECK(drop_on_congestion(t));  // the record never stalls the robot: what is dropped is in its ring
        CHECK(!best_effort(t));
    }
    CHECK(drop_on_congestion(rec_table_topic("odom")));
    CHECK(drop_on_congestion(rec_table_topic("explore-trace")));
    CHECK(!drop_on_congestion("rec/tablex"));
    CHECK(!drop_on_congestion(TOPIC_REC_REPLAY));
    CHECK(!drop_on_congestion("event"));
    CHECK(!drop_on_congestion("cmd/stop"));
    CHECK(!best_effort("event"));
    CHECK(!best_effort("cmd/stop"));
    CHECK(!best_effort("cmd/home"));
    CHECK(json_endpoints("") == "[]");
    CHECK(json_endpoints("tcp/127.0.0.1:7447") == "[\"tcp/127.0.0.1:7447\"]");
    CHECK(json_endpoints(",tcp/a:1,,tcp/b:2,") == "[\"tcp/a:1\",\"tcp/b:2\"]");
    CHECK(json_string("a\"b\\c") == "\"a\\\"b\\\\c\"");
    CHECK(now_ns() > UINT64_C(1700000000) * 1000000000u);

    CHECK(ROBO_DEFAULT_PORT == 7447);
    CHECK(adapter_listen(nullptr) == "tcp/[::]:7447");
    CHECK(adapter_listen("") == "tcp/[::]:7447");
    CHECK(adapter_listen("tcp/127.0.0.1:5000") == "tcp/127.0.0.1:5000");
    CHECK(split_endpoints(",tcp/a:1,,tcp/b:2,") == (std::vector<std::string>{"tcp/a:1", "tcp/b:2"}));
    {
        std::string proto, host, port;
        CHECK(split_endpoint("tcp/[::]:7447", proto, host, port) && proto == "tcp" && host == "::" &&
              port == "7447");
        CHECK(split_endpoint("tcp/10.0.0.2:9?x=1", proto, host, port) && host == "10.0.0.2" && port == "9");
        CHECK(!split_endpoint("tcp/nohost", proto, host, port));
    }
    const std::vector<std::string> addrs{"192.168.2.31", "10.0.0.2"};
    CHECK(advertised_endpoints("tcp/[::]:7447", addrs) ==
          (std::vector<std::string>{"tcp/192.168.2.31:7447", "tcp/10.0.0.2:7447"}));
    CHECK(advertised_endpoints("tcp/0.0.0.0:7447", {}) == (std::vector<std::string>{"tcp/127.0.0.1:7447"}));
    CHECK(advertised_endpoints("tcp/127.0.0.1:5000,tcp/[::]:6000", {"10.0.0.2"}) ==
          (std::vector<std::string>{"tcp/127.0.0.1:5000", "tcp/10.0.0.2:6000"}));
    CHECK(!host_name().empty());
    for (const auto& a : local_ipv4_addresses()) CHECK(a != "127.0.0.1" && !a.empty());
    CHECK(pick_free_port() != 0);

    ::setenv("ROBO_ZENOH_MODE", "peer", 1);
    ::setenv("ROBO_ZENOH_LISTEN", "tcp/127.0.0.1:0", 1);
    ::setenv("ROBO_ZENOH_SCOUTING", "0", 1);
    try {
        zenoh::Config cfg = config_from_env();
        (void)cfg;
        CHECK(true);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "config_from_env: %s\n", e.what());
        CHECK(false);
    }
    std::printf("test_bus_env: %d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
