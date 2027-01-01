#include "bench.hpp"
#include <cstdlib>
#include <stdexcept>
namespace bench {
std::int32_t Motor::enable() {
    if (std::getenv("BENCH_THROW")) throw std::runtime_error("fixture exception");
    mode = 8;
    return 0;
}
std::int32_t Motor::disable() { mode = 4; return 0; }
std::int32_t Motor::stop() { return disable(); }
Reading Motor::sample(std::uint32_t channel) const {
    if (channel != 7) throw std::out_of_range("channel");
    return {{30.0}, {mode, 1}};
}
}
