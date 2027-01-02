#pragma once
#include <memory>
#include <string>

namespace demo {
struct Arm {};
struct Hand {};
enum class Error { MissingAddress = -10, Timeout = -11 };

template<class Model>
class Session {
    explicit Session(std::string address);
public:
    static std::shared_ptr<Session> create(std::string address);
    ~Session() noexcept;
    bool connect(int retries = 1);
    bool connected() const;
    void disconnect();
};

class Direct {
public:
    explicit Direct(std::string address);
    ~Direct() noexcept;
    bool connect();
    void disconnect();
};
}
