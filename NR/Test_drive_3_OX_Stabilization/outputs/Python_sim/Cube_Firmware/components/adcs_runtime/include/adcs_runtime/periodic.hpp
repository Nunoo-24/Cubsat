#pragma once
#include <algorithm>
#include <cstdint>
#include <limits>
namespace adcs_runtime {
struct TimingStats {
    std::uint64_t starts=0, skipped=0, max_lateness_us=0, max_duration_us=0, overruns=0;
    bool clock_fault=false;
};
// Actual-clock diagnostics. One opportunity after a gap, never a catch-up burst.
class Periodic {
public:
    explicit Periodic(std::uint64_t period_us) noexcept:period_(period_us){}
    bool begin(std::uint64_t now) noexcept {
        if(stats_.clock_fault)return false;
        if(!period_ || running_ || (seen_ && now<last_)){stats_.clock_fault=true;return false;}
        last_=now;
        if(!seen_){next_=now;seen_=true;}
        if(now<next_)return false;
        const auto late=now-next_;const auto skipped=late/period_;
        stats_.max_lateness_us=std::max(stats_.max_lateness_us,late);
        stats_.skipped+=skipped;
        const auto advance=period_-late%period_;
        if(now>std::numeric_limits<std::uint64_t>::max()-advance){stats_.clock_fault=true;return false;}
        next_=now+advance;started_=now;running_=true;++stats_.starts;return true;
    }
    void finish(std::uint64_t now) noexcept {
        if(!running_ || now<started_){stats_.clock_fault=true;return;}
        const auto elapsed=now-started_;
        stats_.max_duration_us=std::max(stats_.max_duration_us,elapsed);
        if(elapsed>period_)++stats_.overruns;
        last_=now;running_=false;
    }
    const TimingStats& stats() const noexcept {return stats_;}
private:
    std::uint64_t period_,next_=0,last_=0,started_=0;
    bool seen_=false,running_=false;
    TimingStats stats_;
};
} // namespace adcs_runtime
