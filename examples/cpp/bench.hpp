#pragma once
#include <cstdint>
namespace bench {
struct Reading {
    struct { double degrees; } wrist;
    struct { std::int32_t mode; std::uint32_t age; } health;
};
class Motor {
    std::int32_t mode = 4;
public:
    std::int32_t enable();
    std::int32_t disable();
    std::int32_t stop();
    Reading sample(std::uint32_t channel) const;
};
}
