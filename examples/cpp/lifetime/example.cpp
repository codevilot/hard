#include "session.hpp"

bool example(std::string address) {
    auto device = demo::Session<demo::Arm>::create(address);
    if (!device || !device->connect()) return false;
    bool available = device->connected();
    device->disconnect();
    return available;
}
