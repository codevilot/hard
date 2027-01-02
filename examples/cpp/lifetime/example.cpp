#include "session.hpp"

bool example(std::string address) {
    auto device = demo::Session<demo::Arm>::create(address);
    if (!device) return false;

    // This fixture permits disconnect after any connection attempt, including
    // a partial connection. Check that contract before adapting another SDK.
    bool available = false;
    try {
        available = device->connect() && device->connected();
    } catch (...) {
        device->disconnect();
        throw;
    }
    device->disconnect();
    return available;
}
