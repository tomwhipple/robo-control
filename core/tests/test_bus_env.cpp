// Key names and config from the environment; does not open a session.
#include <cstdio>
#include <cstdlib>
#include <string>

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
    CHECK(!best_effort("event"));
    CHECK(!best_effort("cmd/stop"));
    CHECK(json_endpoints("") == "[]");
    CHECK(json_endpoints("tcp/127.0.0.1:7447") == "[\"tcp/127.0.0.1:7447\"]");
    CHECK(json_endpoints(",tcp/a:1,,tcp/b:2,") == "[\"tcp/a:1\",\"tcp/b:2\"]");
    CHECK(json_string("a\"b\\c") == "\"a\\\"b\\\\c\"");
    CHECK(now_ns() > UINT64_C(1700000000) * 1000000000u);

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
