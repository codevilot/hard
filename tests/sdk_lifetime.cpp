// Link the actual example against an in-memory fault injector, never a vendor SDK.
#include "session.hpp"
#include <cassert>
#include <string_view>
#include <vector>

bool example(std::string address);

namespace {
enum class Fault { none, no_owner, create, rejected, connect, stale, status, disconnect };
Fault fault;
std::vector<std::string_view> events;
std::weak_ptr<demo::Session<demo::Arm>> owner;
void record(std::string_view event, Fault fail) {
    events.push_back(event);
    if (fault == fail) throw fail;
}
}

namespace demo {
template<class M> Session<M>::Session(std::string) {}
template<class M> Session<M>::~Session() noexcept { events.push_back("destroy"); }
template<class M>
std::shared_ptr<Session<M>> Session<M>::create(std::string address) {
    record("create", Fault::create);
    if (fault == Fault::no_owner) return {};
    auto session = std::shared_ptr<Session<M>>(new Session<M>(address));
    owner = session;
    return session;
}
template<class M> bool Session<M>::connect(int) {
    record("connect", Fault::connect);
    return fault != Fault::rejected;
}
template<class M> bool Session<M>::connected() const {
    record("status", Fault::status);
    return fault != Fault::stale;
}
template<class M> void Session<M>::disconnect() {
    record("disconnect", Fault::disconnect);
}
template class Session<Arm>;
}

static void attempt(Fault injection) {
    events.clear();
    fault = injection;
    Fault thrown = Fault::none;
    bool ok = false;
    try {
        ok = example("memory");
    } catch (Fault reason) {
        thrown = reason;
    }
    const bool raises = fault == Fault::create || fault == Fault::connect ||
                        fault == Fault::status || fault == Fault::disconnect;
    assert(thrown == (raises ? fault : Fault::none));
    assert(ok == (fault == Fault::none));
    assert(owner.expired());
    std::vector<std::string_view> expected{"create"};
    if (fault != Fault::create && fault != Fault::no_owner) {
        expected.push_back("connect");
        if (fault != Fault::rejected && fault != Fault::connect) expected.push_back("status");
        expected.push_back("disconnect");
        expected.push_back("destroy");
    }
    assert(events == expected);
}

int main() {
    for (Fault failure : {Fault::no_owner, Fault::create, Fault::rejected,
                          Fault::connect, Fault::stale, Fault::status, Fault::disconnect}) {
        attempt(failure);
        attempt(Fault::none);
    }
}
