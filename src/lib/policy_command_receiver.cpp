#include "policy_command_receiver.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

using boost::asio::ip::udp;

PolicyCommandReceiver::PolicyCommandReceiver(int port)
    : socket(context, udp::endpoint(boost::asio::ip::address_v4::loopback(), port)) {
    receive();
    worker = std::thread([this] { context.run(); });
}

PolicyCommandReceiver::~PolicyCommandReceiver() {
    context.stop();
    worker.join();
}

boost::optional<PolicyCommand> PolicyCommandReceiver::latest() {
    std::unique_lock<std::mutex> lock(mutex, std::try_to_lock);
    if (lock.owns_lock()) {
        return command;
    }
    return boost::none;
}

boost::optional<PolicyCommand> PolicyCommandReceiver::latestStart() {
    std::lock_guard<std::mutex> lock(mutex);
    return start;
}

void PolicyCommandReceiver::receive() {
    socket.async_receive_from(boost::asio::buffer(buffer), sender,
        [this](const boost::system::error_code& error, std::size_t size) {
            if (!error && size == sizeof(PolicyCommand)) {
                PolicyCommand received;
                std::memcpy(&received, buffer.data(), sizeof(received));
                const auto now = std::chrono::steady_clock::now().time_since_epoch();
                const auto now_ns = uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
                const auto finite = [](double position) { return std::isfinite(position); };
                if (received.state_time_ns > received.session &&
                    received.state_time_ns <= now_ns &&
                    std::all_of(std::begin(received.position), std::end(received.position), finite)) {
                    std::lock_guard<std::mutex> lock(mutex);
                    auto& latest = received.session ? command : start;
                    if (!latest || received.state_time_ns > latest->state_time_ns) {
                        latest = received;
                    }
                }
            }
            if (error != boost::asio::error::operation_aborted) {
                receive();
            }
        });
}
