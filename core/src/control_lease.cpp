#include "robo/control_lease.hpp"

#include <limits>

namespace robo {

void ControlLease::clear_holder() {
    holder_id_.clear();
    holder_role_ = Role::Unspecified;
    holder_label_.clear();
    held_since_ms_ = 0;
    last_heartbeat_ms_ = 0;
    ++version_;
}

int64_t ControlLease::deadline_ms() const {
    return held() ? last_heartbeat_ms_ + timeout_ms_ : std::numeric_limits<int64_t>::max();
}

bool ControlLease::tick(int64_t now_ms) {
    if (!held() || now_ms - last_heartbeat_ms_ < timeout_ms_) return false;
    expired_holder_ = holder_id_;
    clear_holder();
    return true;
}

TakeOutcome ControlLease::take(const std::string& controller_id, Role role,
                               const std::string& label, int64_t now_ms) {
    TakeOutcome out{};
    out.expired = tick(now_ms);
    if (controller_id.empty()) {
        out.result = TakeResult::Denied;
        out.previous_holder = holder_id_;
        return out;
    }
    if (held() && holder_id_ == controller_id) {
        out.result = TakeResult::Retaken;
        if (holder_role_ != role || holder_label_ != label || stopped_) ++version_;
    } else if (!held()) {
        out.result = TakeResult::Granted;
        held_since_ms_ = now_ms;
        ++version_;
    } else if (role == Role::Human) {
        out.result = TakeResult::Preempted;
        out.previous_holder = holder_id_;
        held_since_ms_ = now_ms;
        ++version_;
    } else {
        out.result = TakeResult::Denied;
        out.previous_holder = holder_id_;
        return out;
    }
    holder_id_ = controller_id;
    holder_role_ = role;
    holder_label_ = label;
    last_heartbeat_ms_ = now_ms;
    stopped_ = false;
    return out;
}

Outcome<ReleaseResult> ControlLease::release(const std::string& controller_id, int64_t now_ms) {
    Outcome<ReleaseResult> out{};
    out.expired = tick(now_ms);
    if (!held() || holder_id_ != controller_id) {
        out.result = ReleaseResult::NotHolder;
        return out;
    }
    clear_holder();
    out.result = ReleaseResult::Released;
    return out;
}

Outcome<StopResult> ControlLease::stop(int64_t now_ms) {
    Outcome<StopResult> out{};
    out.expired = tick(now_ms);
    if (stopped_) {
        out.result = StopResult::AlreadyLatched;
        return out;
    }
    stopped_ = true;
    ++version_;
    out.result = StopResult::Latched;
    return out;
}

Outcome<IntentResult> ControlLease::accept_intent(const std::string& controller_id,
                                                  int64_t now_ms) {
    Outcome<IntentResult> out{};
    out.expired = tick(now_ms);
    if (!held() || holder_id_ != controller_id) {
        ++dropped_;
        out.result = IntentResult::DropNotHolder;
        return out;
    }
    last_heartbeat_ms_ = now_ms;
    if (stopped_) {
        ++dropped_;
        out.result = IntentResult::DropStopped;
        return out;
    }
    out.result = IntentResult::Relay;
    return out;
}

Outcome<HomeResult> ControlLease::accept_home(const std::string& controller_id, int64_t now_ms) {
    Outcome<HomeResult> out{};
    out.expired = tick(now_ms);
    if (!held() || holder_id_ != controller_id) {
        out.result = HomeResult::DenyNotHolder;
        return out;
    }
    last_heartbeat_ms_ = now_ms;
    out.result = stopped_ ? HomeResult::DenyStopped : HomeResult::Accept;
    return out;
}

Outcome<CliResult> ControlLease::accept_cli(const std::string& controller_id, int64_t now_ms) {
    Outcome<CliResult> out{};
    out.expired = tick(now_ms);
    if (!held() || holder_id_ != controller_id) {
        out.result = CliResult::DenyNotHolder;
        return out;
    }
    last_heartbeat_ms_ = now_ms;
    if (holder_role_ != Role::Human) {
        out.result = CliResult::DenyNotHuman;
    } else {
        out.result = stopped_ ? CliResult::DenyStopped : CliResult::Accept;
    }
    return out;
}

const char* to_string(Role role) {
    switch (role) {
        case Role::Human: return "human";
        case Role::Agent: return "agent";
        default: return "unspecified";
    }
}

}  // namespace robo
