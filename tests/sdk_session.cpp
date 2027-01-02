// In-memory C++ library for the generated connection bridge. No device I/O.
#include <cstdio>
#include <memory>
#include <string>

namespace sample {
template<class Model>
class Client {
    std::string mode;
    int reads = 0;
public:
    explicit Client(std::string address);
    ~Client() noexcept;
    static std::shared_ptr<Client> create(std::string address);
    static std::unique_ptr<Client> unique(std::string address);
    bool connect(int retries = 1);
    bool connected();
    void disconnect();
};

#ifdef IMPLEMENT_FIXTURE
template<class M> Client<M>::Client(std::string address) : mode(address) {
    std::puts("construct");
    if (mode == "throw_create") throw 1;
}
template<class M> Client<M>::~Client() noexcept { std::puts("destroy"); }
template<class M> std::shared_ptr<Client<M>> Client<M>::create(std::string address) {
    if (address == "null") return {};
    return std::make_shared<Client<M>>(address);
}
template<class M> std::unique_ptr<Client<M>> Client<M>::unique(std::string address) {
    return std::make_unique<Client<M>>(address);
}
template<class M> bool Client<M>::connect(int) {
    std::puts("connect");
    if (mode == "throw_connect") throw 2;
    return mode != "reject";
}
template<class M> bool Client<M>::connected() {
    std::printf("status %d\n", ++reads);
    if (mode == "throw_status") throw 3;
    return mode != "lost" || reads == 1;
}
template<class M> void Client<M>::disconnect() {
    std::puts("disconnect");
    if (mode == "throw_close") throw 4;
}
template class Client<int>;
#endif
}
