#include "adcs_runtime/features/motor_pulse/single_motor_pulse.hpp"

#include <cstdio>

namespace {
int failures = 0;
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); ++failures; } } while (false)

struct Fake {
    bool idle = true;
    bool send_ok = true;
    bool stop_ok = true;
    adcs_runtime::SingleMotorPulseIo::Feedback feedback =
        adcs_runtime::SingleMotorPulseIo::Feedback::RunningHealthy;
    int starts = 0;
    int selected_stops = 0;
    int all_stops = 0;
    std::uint8_t slot = 0;
    double current = 0.0;
    std::uint32_t watchdog = 0;
    static bool all_idle(void* p, std::uint64_t) { return static_cast<Fake*>(p)->idle; }
    static bool start(void* p, std::uint8_t slot, double current, std::uint32_t watchdog) {
        auto& self = *static_cast<Fake*>(p);
        ++self.starts; self.slot = slot; self.current = current; self.watchdog = watchdog;
        return self.send_ok;
    }
    static bool stop(void* p, std::uint8_t slot) {
        auto& self = *static_cast<Fake*>(p); ++self.selected_stops; self.slot = slot;
        return self.stop_ok;
    }
    static bool stop_all(void* p) { ++static_cast<Fake*>(p)->all_stops; return true; }
    static adcs_runtime::SingleMotorPulseIo::Feedback sample(void* p, std::uint8_t,
            bool expect_stopped, std::uint64_t after, std::uint64_t now) {
        auto result = static_cast<Fake*>(p)->feedback;
        if (expect_stopped && result == adcs_runtime::SingleMotorPulseIo::Feedback::RunningHealthy)
            return now > after ? adcs_runtime::SingleMotorPulseIo::Feedback::StoppedHealthy :
                adcs_runtime::SingleMotorPulseIo::Feedback::Waiting;
        return result;
    }
    adcs_runtime::SingleMotorPulseIo io() {
        return {this, all_idle, start, stop, stop_all, sample};
    }
};

adcs_runtime::SingleMotorPulseConfig config() {
    return {true, true, true, true, true, 2, 0.5, 18.0, 26.0, 500'000, 100'000, 300'000};
}
}

int main() {
    using namespace adcs_runtime;
    {
        Fake f;
        SingleMotorPulse pulse(config(), f.io());
        CHECK(pulse.state() == SingleMotorPulseState::Idle);
        CHECK(pulse.start(10'000));
        CHECK(f.starts == 1 && f.slot == 2 && f.current == 0.5 && f.watchdog == 100'000);
        CHECK(!pulse.start(20'000)); // duplicate start cannot extend the pulse
        pulse.poll(60'000);
        CHECK(f.starts == 2); // refresh is Cube-owned
        for (std::uint64_t t = 110'000; t <= 960'000; t += 50'000) pulse.poll(t);
        CHECK(f.watchdog == 50'000); // final command watchdog reaches the 1 s cutoff
        pulse.poll(1'010'000);
        CHECK(pulse.state() == SingleMotorPulseState::Stopping && f.selected_stops == 1);
        pulse.poll(1'020'000);
        CHECK(pulse.state() == SingleMotorPulseState::Complete && pulse.stop_confirmed());
        CHECK(!pulse.start(1'030'000)); // single pulse is never repeated automatically
    }
    {
        Fake f;
        SingleMotorPulse pulse(config(), f.io());
        f.idle = false;
        CHECK(!pulse.start(1));
        CHECK(pulse.state() == SingleMotorPulseState::Idle && f.starts == 0);
    }
    {
        Fake f;
        SingleMotorPulse pulse(config(), f.io());
        CHECK(pulse.start(1));
        pulse.abort();
        CHECK(pulse.state() == SingleMotorPulseState::Stopping);
        pulse.poll(2);
        CHECK(pulse.state() == SingleMotorPulseState::Aborted && pulse.stop_confirmed());
    }
    {
        Fake f;
        SingleMotorPulse pulse(config(), f.io());
        CHECK(pulse.start(1));
        pulse.link_lost();
        CHECK(pulse.state() == SingleMotorPulseState::Stopping && f.all_stops == 1);
        f.feedback = SingleMotorPulseIo::Feedback::Waiting;
        pulse.poll(300'001);
        CHECK(pulse.state() == SingleMotorPulseState::Fault && pulse.stop_unconfirmed());
    }
    {
        Fake f;
        auto c = config(); c.output_limit_verified = false;
        SingleMotorPulse pulse(c, f.io());
        CHECK(pulse.state() == SingleMotorPulseState::Disabled);
        CHECK(!pulse.start(0) && f.starts == 0);
    }
    return failures ? 1 : 0;
}
