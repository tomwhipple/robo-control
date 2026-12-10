// The adapter-side control rules (docs/interfaces.md section 2) as pure logic. Time is injected
// as a monotonic millisecond count; nothing here reads a clock, does I/O or allocates per call
// beyond the holder strings.
#pragma once

#include <cstdint>
#include <string>

namespace robo {

constexpr int64_t LEASE_TIMEOUT_MS = 3000;

// Values match robo.v1.Role.
enum class Role : int { Unspecified = 0, Human = 1, Agent = 2 };

enum class TakeResult {
    Granted,    // control was free -> CONTROL_TAKEN
    Retaken,    // the holder took again; held_since kept -> CONTROL_TAKEN
    Preempted,  // a human took it from the previous holder -> CONTROL_TAKEN
    Denied,     // -> CONTROL_DENIED
};

enum class ReleaseResult {
    Released,   // -> CONTROL_RELEASED, send the firmware's stop
    NotHolder,  // ignored
};

enum class StopResult {
    Latched,         // the latch was clear -> Event STOP; send the firmware's stop
    AlreadyLatched,  // send the firmware's stop again, no new Event
};

enum class IntentResult {
    Relay,           // send exactly one firmware command
    DropNotHolder,   // no holder, or someone else holds control
    DropStopped,     // a Stop is latched
};

enum class HomeResult {
    Accept,          // -> Event HOME; send the firmware's home
    DenyNotHolder,   // no holder, or someone else holds control -> HOME_DENIED
    DenyStopped,     // a Stop is latched -> HOME_DENIED
};

// A line for the robot's own text command line (docs/interfaces.md section 12): only the holder, only a human holder
// (an agent may not, as it may not arm), and not while a Stop is latched.
enum class CliResult {
    Accept,          // relay the line to the robot
    DenyNotHolder,   // no holder, or someone else holds control -> CLI_DENIED
    DenyNotHuman,    // the holder is not ROLE_HUMAN -> CLI_DENIED
    DenyStopped,     // a Stop is latched -> CLI_DENIED
};

// Every operation first expires a lease that ran out by `now_ms`. When that happens, `expired`
// is true: the adapter reports CONTROL_EXPIRED (and sends the firmware's stop) before acting on
// `result`.
template <class R>
struct Outcome {
    R result;
    bool expired = false;
};

struct TakeOutcome : Outcome<TakeResult> {
    std::string previous_holder;  // set for Preempted; for Denied, the current holder
};

class ControlLease {
public:
    explicit ControlLease(int64_t timeout_ms = LEASE_TIMEOUT_MS) : timeout_ms_(timeout_ms) {}

    // Granted when free, when the requester is the holder, or when the requester is human.
    // A granted take clears the stop latch and starts the heartbeat.
    TakeOutcome take(const std::string& controller_id, Role role, const std::string& label,
                     int64_t now_ms);
    Outcome<ReleaseResult> release(const std::string& controller_id, int64_t now_ms);
    Outcome<StopResult> stop(int64_t now_ms);
    // An Intent from the holder is its heartbeat even while a Stop is latched; it is relayed only
    // when no Stop is latched.
    Outcome<IntentResult> accept_intent(const std::string& controller_id, int64_t now_ms);
    // Home is a motion command: accepted only from the holder and only when no Stop is latched.
    // From the holder it is a heartbeat like an Intent, accepted or not. Denials are not counted
    // in dropped().
    Outcome<HomeResult> accept_home(const std::string& controller_id, int64_t now_ms);
    // A CLI line: accepted only from a human holder with no Stop latched. From the holder it is a
    // heartbeat like an Intent, accepted or not. Denials are not counted in dropped().
    Outcome<CliResult> accept_cli(const std::string& controller_id, int64_t now_ms);
    // Call regularly; true when the lease expired at this call (-> CONTROL_EXPIRED, firmware stop).
    // A lease expires once `now_ms - last heartbeat >= timeout`.
    bool tick(int64_t now_ms);

    bool held() const { return !holder_id_.empty(); }
    const std::string& holder_id() const { return holder_id_; }
    Role holder_role() const { return holder_role_; }
    const std::string& holder_label() const { return holder_label_; }
    int64_t held_since_ms() const { return held_since_ms_; }
    // The holder whose lease expired most recently, for the CONTROL_EXPIRED event.
    const std::string& expired_holder() const { return expired_holder_; }
    int64_t last_heartbeat_ms() const { return last_heartbeat_ms_; }
    // When the lease will expire without another heartbeat; INT64_MAX when free.
    int64_t deadline_ms() const;
    bool stopped() const { return stopped_; }
    uint64_t dropped() const { return dropped_; }
    // Bumped whenever holder, role, label, held_since or stopped change: publish ControlState
    // when it differs from the last one published.
    uint64_t version() const { return version_; }
    int64_t timeout_ms() const { return timeout_ms_; }

private:
    void clear_holder();

    int64_t timeout_ms_;
    std::string holder_id_;
    Role holder_role_ = Role::Unspecified;
    std::string holder_label_;
    std::string expired_holder_;
    int64_t held_since_ms_ = 0;
    int64_t last_heartbeat_ms_ = 0;
    bool stopped_ = false;
    uint64_t dropped_ = 0;
    uint64_t version_ = 0;
};

const char* to_string(Role role);

}  // namespace robo
