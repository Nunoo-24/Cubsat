// Host-only interoperability harness. All values are explicitly fictitious.
#include "adcs_tmtc/session.hpp"
#include <array>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
int main(int argc, char** argv) {
#ifdef _WIN32
    _setmode(_fileno(stdin),_O_BINARY); _setmode(_fileno(stdout),_O_BINARY);
#endif
    adcs::TelemetrySnapshot s;
    s.uptime_ms=1234;
    s.attitude.meta={1000,adcs::ClockDomain::Simulation,adcs::DataSource::Simulated,adcs::SampleValidity::Valid,2};
    s.attitude.body_to_world={1,0,0,0}; s.attitude.body_rate_rad_s={0.1,0.2,0.3};
    s.wheels.meta=s.attitude.meta; s.wheels.relative_rad_s={4,5,6};
    adcs_tmtc::Session session;
    const adcs_tmtc::OutputSink sink{[](void*,const char* p,std::size_t n) {return std::fwrite(p,1,n,stdout)==n;},nullptr};
    if (argc>1 && std::string_view(argv[1])=="publish") {
        return session.publish_attitude(s,{1000,adcs::ClockDomain::Simulation,2,250000},17,sink) ? 0 : 2;
    }
    const auto chunk=argc>1 ? std::strtoul(argv[1],nullptr,10) : 256UL;
    if (!chunk || chunk>2048) return 3;
    std::array<char,2048> buffer{};
    while (const auto n=std::fread(buffer.data(),1,chunk,stdin)) {
        if (session.receive(buffer.data(),n,s,17,sink).error!=adcs_tmtc::SessionError::None) return 2;
    }
    return std::ferror(stdin) ? 3 : 0;
}
