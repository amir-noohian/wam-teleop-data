#pragma once

#include <array>
#include <cstdint>
#include <mutex>
#include <thread>

#include <boost/asio.hpp>
#include <boost/optional.hpp>

// Little-endian layout shared with policy/run_policy.py.
struct PolicyCommand {
    uint64_t session; // Zero advertises the model's start pose while disarmed.
    uint64_t state_time_ns;
    double position[7];
};

static_assert(sizeof(PolicyCommand) == 72, "Policy command layout changed");

class PolicyCommandReceiver {
public:
    explicit PolicyCommandReceiver(int port);
    ~PolicyCommandReceiver();

    boost::optional<PolicyCommand> latest();
    boost::optional<PolicyCommand> latestStart();

private:
    void receive();

    boost::asio::io_context context;
    boost::asio::ip::udp::socket socket;
    boost::asio::ip::udp::endpoint sender;
    std::array<char, sizeof(PolicyCommand) + 1> buffer;
    std::mutex mutex;
    boost::optional<PolicyCommand> command;
    boost::optional<PolicyCommand> start;
    std::thread worker;
};
