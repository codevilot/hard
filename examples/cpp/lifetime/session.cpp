// Symbol fixture only. No transport or device I/O.
#include "session.hpp"

namespace demo {
template<class M> Session<M>::Session(std::string) {}
template<class M> Session<M>::~Session() noexcept = default;
template<class M>
std::shared_ptr<Session<M>> Session<M>::create(std::string address) {
    return std::shared_ptr<Session<M>>(new Session<M>(address));
}
template<class M> bool Session<M>::connect(int) { return false; }
template<class M> bool Session<M>::connected() const { return false; }
template<class M> void Session<M>::disconnect() {}
template class Session<Arm>;
template class Session<Hand>;

Direct::Direct(std::string) {}
Direct::~Direct() noexcept = default;
bool Direct::connect() { return false; }
void Direct::disconnect() {}
}
