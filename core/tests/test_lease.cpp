#include <cstdio>
#include <cstdlib>
#include <string>

#include "robo/control_lease.hpp"

using robo::ControlLease;
using robo::CliResult;
using robo::HomeResult;
using robo::IntentResult;
using robo::ReleaseResult;
using robo::Role;
using robo::StopResult;
using robo::TakeResult;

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

static const Role H = Role::Human;
static const Role A = Role::Agent;
static const Role U = Role::Unspecified;

static void test_take_when_free() {
    ControlLease l;
    CHECK(!l.held());
    CHECK(l.deadline_ms() == INT64_MAX);
    auto r = l.take("a1", A, "agent", 100);
    CHECK(r.result == TakeResult::Granted);
    CHECK(!r.expired);
    CHECK(l.held());
    CHECK(l.holder_id() == "a1");
    CHECK(l.holder_role() == A);
    CHECK(l.holder_label() == "agent");
    CHECK(l.held_since_ms() == 100);
    CHECK(l.deadline_ms() == 100 + robo::LEASE_TIMEOUT_MS);
}

// Requester role x holder role; same holder always re-takes.
static void test_preemption_matrix() {
    struct Case {
        Role holder;
        Role requester;
        TakeResult expect;
    };
    const Case cases[] = {
        {H, H, TakeResult::Preempted}, {A, H, TakeResult::Preempted}, {U, H, TakeResult::Preempted},
        {H, A, TakeResult::Denied},    {A, A, TakeResult::Denied},    {U, A, TakeResult::Denied},
        {H, U, TakeResult::Denied},    {A, U, TakeResult::Denied},    {U, U, TakeResult::Denied},
    };
    for (const auto& c : cases) {
        ControlLease l;
        l.take("first", c.holder, "one", 0);
        const uint64_t v = l.version();
        auto r = l.take("second", c.requester, "two", 10);
        CHECK(r.result == c.expect);
        if (c.expect == TakeResult::Preempted) {
            CHECK(r.previous_holder == "first");
            CHECK(l.holder_id() == "second");
            CHECK(l.holder_role() == c.requester);
            CHECK(l.holder_label() == "two");
            CHECK(l.held_since_ms() == 10);
            CHECK(l.version() > v);
        } else {
            CHECK(r.previous_holder == "first");
            CHECK(l.holder_id() == "first");
            CHECK(l.held_since_ms() == 0);
            CHECK(l.version() == v);
        }
        auto again = l.take(l.holder_id(), c.requester, "x", 20);
        CHECK(again.result == TakeResult::Retaken);
    }
}

static void test_retake_keeps_held_since_and_refreshes() {
    ControlLease l;
    l.take("a1", A, "agent", 1000);
    const uint64_t v = l.version();
    auto r = l.take("a1", A, "agent", 2500);
    CHECK(r.result == TakeResult::Retaken);
    CHECK(l.held_since_ms() == 1000);
    CHECK(l.last_heartbeat_ms() == 2500);
    CHECK(l.version() == v);  // nothing visible changed
    CHECK(!l.tick(2500 + robo::LEASE_TIMEOUT_MS - 1));
    CHECK(l.held());
    // A re-take that changes the label is a visible change.
    l.take("a1", A, "agent 2", 2600);
    CHECK(l.version() > v);
    CHECK(l.holder_label() == "agent 2");
    CHECK(l.held_since_ms() == 1000);
}

static void test_empty_controller_id_denied() {
    ControlLease l;
    auto r = l.take("", H, "nobody", 0);
    CHECK(r.result == TakeResult::Denied);
    CHECK(!l.held());
}

static void test_expiry_boundary() {
    ControlLease l;
    l.take("c", H, "console", 1000);
    CHECK(!l.tick(1000 + robo::LEASE_TIMEOUT_MS - 1));
    CHECK(l.held());
    const uint64_t v = l.version();
    CHECK(l.tick(1000 + robo::LEASE_TIMEOUT_MS));
    CHECK(l.expired_holder() == "c");
    CHECK(!l.held());
    CHECK(l.holder_id().empty());
    CHECK(l.holder_role() == Role::Unspecified);
    CHECK(l.version() > v);
    CHECK(!l.tick(1000 + robo::LEASE_TIMEOUT_MS + 1));  // expires once
}

static void test_intent_heartbeat() {
    ControlLease l;
    l.take("c", H, "console", 0);
    for (int64_t t = 50; t <= 10000; t += 50) {
        CHECK(l.accept_intent("c", t).result == IntentResult::Relay);
        CHECK(!l.tick(t));
    }
    CHECK(l.held());
    CHECK(l.dropped() == 0);
    CHECK(l.tick(10000 + robo::LEASE_TIMEOUT_MS));
}

static void test_intent_after_deadline_reports_expiry() {
    ControlLease l;
    l.take("c", H, "console", 0);
    auto r = l.accept_intent("c", robo::LEASE_TIMEOUT_MS);
    CHECK(r.expired);
    CHECK(r.result == IntentResult::DropNotHolder);
    CHECK(!l.held());
    CHECK(l.dropped() == 1);
    auto r2 = l.accept_intent("c", robo::LEASE_TIMEOUT_MS - 1 + 3);
    CHECK(!r2.expired);
}

static void test_take_after_deadline_reports_expiry() {
    ControlLease l;
    l.take("a", A, "agent", 0);
    auto r = l.take("b", A, "agent b", robo::LEASE_TIMEOUT_MS + 5);
    CHECK(r.expired);
    CHECK(r.result == TakeResult::Granted);
    CHECK(l.holder_id() == "b");
    CHECK(l.held_since_ms() == robo::LEASE_TIMEOUT_MS + 5);
}

static void test_non_holder_intents_dropped() {
    ControlLease l;
    CHECK(l.accept_intent("x", 0).result == IntentResult::DropNotHolder);  // free
    l.take("c", H, "console", 0);
    CHECK(l.accept_intent("x", 10).result == IntentResult::DropNotHolder);
    CHECK(l.accept_intent("", 20).result == IntentResult::DropNotHolder);
    CHECK(l.dropped() == 3);
    // A non-holder's intents are not the holder's heartbeat.
    for (int64_t t = 100; t < robo::LEASE_TIMEOUT_MS; t += 100) l.accept_intent("x", t);
    CHECK(l.tick(robo::LEASE_TIMEOUT_MS));
}

static void test_stop_latch() {
    ControlLease l;
    l.take("c", H, "console", 0);
    const uint64_t v = l.version();
    auto s = l.stop(100);
    CHECK(s.result == StopResult::Latched);
    CHECK(l.stopped());
    CHECK(l.version() > v);
    CHECK(l.held());  // a stop does not release control
    CHECK(l.holder_id() == "c");
    const uint64_t v2 = l.version();
    CHECK(l.stop(110).result == StopResult::AlreadyLatched);
    CHECK(l.version() == v2);
    for (int64_t t = 150; t <= 1000; t += 50) {
        CHECK(l.accept_intent("c", t).result == IntentResult::DropStopped);
    }
    CHECK(l.dropped() == 18);
    // The holder's dropped intents still keep the lease alive.
    CHECK(!l.tick(1000 + robo::LEASE_TIMEOUT_MS - 1));
    // The holder re-takes to resume; held_since is kept.
    auto r = l.take("c", H, "console", 1100);
    CHECK(r.result == TakeResult::Retaken);
    CHECK(!l.stopped());
    CHECK(l.version() > v2);
    CHECK(l.held_since_ms() == 0);
    CHECK(l.accept_intent("c", 1150).result == IntentResult::Relay);
}

static void test_stop_cleared_only_by_granted_take() {
    ControlLease l;
    l.take("h", H, "human", 0);
    l.stop(10);
    CHECK(l.take("a", A, "agent", 20).result == TakeResult::Denied);
    CHECK(l.stopped());
    CHECK(l.take("h2", H, "human 2", 30).result == TakeResult::Preempted);
    CHECK(!l.stopped());
}

static void test_stop_when_free_latches() {
    ControlLease l;
    CHECK(l.stop(0).result == StopResult::Latched);
    CHECK(l.stopped());
    CHECK(!l.held());
    CHECK(l.take("a", A, "agent", 10).result == TakeResult::Granted);
    CHECK(!l.stopped());
}

static void test_stop_survives_release_and_expiry() {
    ControlLease l;
    l.take("c", H, "console", 0);
    l.stop(10);
    CHECK(l.release("c", 20).result == ReleaseResult::Released);
    CHECK(l.stopped());
    l.take("c", H, "console", 30);
    l.stop(40);
    CHECK(l.tick(30 + robo::LEASE_TIMEOUT_MS));
    CHECK(l.stopped());
}

static void test_release() {
    ControlLease l;
    CHECK(l.release("c", 0).result == ReleaseResult::NotHolder);  // free
    l.take("c", H, "console", 0);
    const uint64_t v = l.version();
    CHECK(l.release("x", 10).result == ReleaseResult::NotHolder);
    CHECK(l.release("", 10).result == ReleaseResult::NotHolder);
    CHECK(l.holder_id() == "c");
    CHECK(l.version() == v);
    auto r = l.release("c", 20);
    CHECK(r.result == ReleaseResult::Released);
    CHECK(!r.expired);
    CHECK(!l.held());
    CHECK(l.version() > v);
    CHECK(l.accept_intent("c", 30).result == IntentResult::DropNotHolder);
    CHECK(!l.tick(20 + robo::LEASE_TIMEOUT_MS));  // nothing left to expire
    // Release after the deadline is an expiry, not a release.
    l.take("c", H, "console", 100);
    auto late = l.release("c", 100 + robo::LEASE_TIMEOUT_MS);
    CHECK(late.expired);
    CHECK(late.result == ReleaseResult::NotHolder);
}

static void test_preempted_holder_loses_relay() {
    ControlLease l;
    l.take("agent", A, "agent", 0);
    CHECK(l.accept_intent("agent", 10).result == IntentResult::Relay);
    l.take("human", H, "console", 20);
    CHECK(l.accept_intent("agent", 30).result == IntentResult::DropNotHolder);
    CHECK(l.accept_intent("human", 40).result == IntentResult::Relay);
    CHECK(l.take("agent", A, "agent", 50).result == TakeResult::Denied);
    CHECK(l.release("agent", 60).result == ReleaseResult::NotHolder);
    CHECK(l.holder_id() == "human");
}

static void test_home_from_holder() {
    ControlLease l;
    l.take("c", H, "console", 0);
    const uint64_t v = l.version();
    auto r = l.accept_home("c", 100);
    CHECK(r.result == HomeResult::Accept);
    CHECK(!r.expired);
    CHECK(l.last_heartbeat_ms() == 100);
    CHECK(l.version() == v);  // nothing visible changed
    CHECK(l.dropped() == 0);
    CHECK(l.held() && l.holder_id() == "c");
}

static void test_home_from_agent_holder() {
    ControlLease l;
    l.take("a", A, "agent", 0);
    CHECK(l.accept_home("a", 10).result == HomeResult::Accept);
}

static void test_home_denied_when_free_or_not_holder() {
    ControlLease l;
    CHECK(l.accept_home("c", 0).result == HomeResult::DenyNotHolder);  // free
    CHECK(l.accept_home("", 0).result == HomeResult::DenyNotHolder);
    CHECK(!l.held());
    l.take("c", H, "console", 0);
    CHECK(l.accept_home("x", 10).result == HomeResult::DenyNotHolder);
    CHECK(l.accept_home("", 20).result == HomeResult::DenyNotHolder);
    CHECK(l.holder_id() == "c");
    CHECK(l.dropped() == 0);
    // A non-holder's Home is not the holder's heartbeat.
    for (int64_t t = 100; t < robo::LEASE_TIMEOUT_MS; t += 100) l.accept_home("x", t);
    CHECK(l.tick(robo::LEASE_TIMEOUT_MS));
    // A preempted holder's Home is denied.
    ControlLease p;
    p.take("agent", A, "agent", 0);
    p.take("human", H, "console", 10);
    CHECK(p.accept_home("agent", 20).result == HomeResult::DenyNotHolder);
    CHECK(p.accept_home("human", 30).result == HomeResult::Accept);
}

static void test_home_denied_while_stopped() {
    ControlLease l;
    l.take("c", H, "console", 0);
    l.stop(10);
    const uint64_t v = l.version();
    auto r = l.accept_home("c", 1000);
    CHECK(r.result == HomeResult::DenyStopped);
    CHECK(l.stopped());
    CHECK(l.version() == v);
    // Still the holder's heartbeat.
    CHECK(l.last_heartbeat_ms() == 1000);
    CHECK(!l.tick(1000 + robo::LEASE_TIMEOUT_MS - 1));
    // A stop latched while free denies too; a granted take clears it.
    ControlLease f;
    f.stop(0);
    CHECK(f.accept_home("c", 5).result == HomeResult::DenyNotHolder);
    f.take("c", H, "console", 10);
    CHECK(f.accept_home("c", 20).result == HomeResult::Accept);
    l.take("c", H, "console", 1100);
    CHECK(l.accept_home("c", 1150).result == HomeResult::Accept);
}

static void test_home_and_expiry() {
    ControlLease l;
    l.take("c", H, "console", 0);
    // Home alone keeps the lease alive.
    for (int64_t t = 2000; t <= 10000; t += 2000) {
        CHECK(l.accept_home("c", t).result == HomeResult::Accept);
        CHECK(!l.tick(t + robo::LEASE_TIMEOUT_MS - 1));
    }
    CHECK(l.held());
    // A Home after the deadline reports the expiry and is denied.
    auto late = l.accept_home("c", 10000 + robo::LEASE_TIMEOUT_MS);
    CHECK(late.expired);
    CHECK(late.result == HomeResult::DenyNotHolder);
    CHECK(!l.held());
    CHECK(l.expired_holder() == "c");
    CHECK(!l.accept_home("c", 10000 + robo::LEASE_TIMEOUT_MS + 1).expired);  // expires once
}

// A CLI line (docs/interfaces.md section 12): only from a human holder with no stop latched.
static void test_cli_from_human_holder() {
    ControlLease l;
    l.take("c", H, "console", 0);
    const uint64_t v = l.version();
    auto r = l.accept_cli("c", 100);
    CHECK(r.result == CliResult::Accept);
    CHECK(!r.expired);
    CHECK(l.last_heartbeat_ms() == 100);
    CHECK(l.version() == v);
    CHECK(l.dropped() == 0);
}

static void test_cli_denied_to_agents_and_unspecified_holders() {
    for (const Role role : {A, U}) {
        ControlLease l;
        l.take("a", role, "agent", 0);
        auto r = l.accept_cli("a", 10);
        CHECK(r.result == CliResult::DenyNotHuman);
        CHECK(l.last_heartbeat_ms() == 10);   // still the holder's heartbeat
        CHECK(l.held() && l.holder_id() == "a");
        CHECK(l.dropped() == 0);
    }
}

static void test_cli_denied_when_free_or_not_holder() {
    ControlLease l;
    CHECK(l.accept_cli("c", 0).result == CliResult::DenyNotHolder);   // free
    CHECK(l.accept_cli("", 0).result == CliResult::DenyNotHolder);
    l.take("c", H, "console", 0);
    CHECK(l.accept_cli("x", 10).result == CliResult::DenyNotHolder);
    CHECK(l.accept_cli("", 20).result == CliResult::DenyNotHolder);
    // A non-holder's line is not the holder's heartbeat.
    for (int64_t t = 100; t < robo::LEASE_TIMEOUT_MS; t += 100) l.accept_cli("x", t);
    CHECK(l.tick(robo::LEASE_TIMEOUT_MS));
    // A human pre-empted by another human loses the CLI with control.
    ControlLease p;
    p.take("h1", H, "console one", 0);
    p.take("h2", H, "console two", 10);
    CHECK(p.accept_cli("h1", 20).result == CliResult::DenyNotHolder);
    CHECK(p.accept_cli("h2", 30).result == CliResult::Accept);
}

static void test_cli_denied_while_stopped() {
    ControlLease l;
    l.take("c", H, "console", 0);
    l.stop(10);
    auto r = l.accept_cli("c", 1000);
    CHECK(r.result == CliResult::DenyStopped);
    CHECK(l.last_heartbeat_ms() == 1000);
    l.take("c", H, "console", 1100);   // a granted take clears the stop
    CHECK(l.accept_cli("c", 1150).result == CliResult::Accept);
    // An agent holder with a stop latched is refused as an agent.
    ControlLease a;
    a.take("a", A, "agent", 0);
    a.stop(5);
    CHECK(a.accept_cli("a", 10).result == CliResult::DenyNotHuman);
}

static void test_cli_after_deadline_reports_expiry() {
    ControlLease l;
    l.take("c", H, "console", 0);
    auto late = l.accept_cli("c", robo::LEASE_TIMEOUT_MS);
    CHECK(late.expired);
    CHECK(late.result == CliResult::DenyNotHolder);
    CHECK(!l.held());
}

static void test_custom_timeout() {
    ControlLease l(100);
    CHECK(l.timeout_ms() == 100);
    l.take("c", H, "console", 0);
    CHECK(!l.tick(99));
    CHECK(l.tick(100));
}

static void test_negative_and_large_times() {
    ControlLease l;
    const int64_t t0 = INT64_C(1) << 50;
    l.take("c", H, "console", t0);
    CHECK(!l.tick(t0 + robo::LEASE_TIMEOUT_MS - 1));
    CHECK(l.tick(t0 + robo::LEASE_TIMEOUT_MS));
    ControlLease n;
    n.take("c", H, "console", -5000);
    CHECK(!n.tick(-5000 + robo::LEASE_TIMEOUT_MS - 1));
    CHECK(n.tick(-5000 + robo::LEASE_TIMEOUT_MS));
}

static void test_role_names() {
    CHECK(std::string(robo::to_string(H)) == "human");
    CHECK(std::string(robo::to_string(A)) == "agent");
    CHECK(std::string(robo::to_string(U)) == "unspecified");
}

int main() {
    test_take_when_free();
    test_preemption_matrix();
    test_retake_keeps_held_since_and_refreshes();
    test_empty_controller_id_denied();
    test_expiry_boundary();
    test_intent_heartbeat();
    test_intent_after_deadline_reports_expiry();
    test_take_after_deadline_reports_expiry();
    test_non_holder_intents_dropped();
    test_stop_latch();
    test_stop_cleared_only_by_granted_take();
    test_stop_when_free_latches();
    test_stop_survives_release_and_expiry();
    test_release();
    test_preempted_holder_loses_relay();
    test_home_from_holder();
    test_home_from_agent_holder();
    test_home_denied_when_free_or_not_holder();
    test_home_denied_while_stopped();
    test_home_and_expiry();
    test_cli_from_human_holder();
    test_cli_denied_to_agents_and_unspecified_holders();
    test_cli_denied_when_free_or_not_holder();
    test_cli_denied_while_stopped();
    test_cli_after_deadline_reports_expiry();
    test_custom_timeout();
    test_negative_and_large_times();
    test_role_names();
    std::printf("test_lease: %d checks, %d failed\n", g_checks, g_failures);
    return g_failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
