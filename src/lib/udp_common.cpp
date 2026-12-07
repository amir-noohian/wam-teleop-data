#include "udp_common.h"

template <size_t DOF>
TelemetrySender<DOF>::TelemetrySender(const std::string& host, int port)
    : socket(io_context) {
    if (port == 0) {
        return;
    }
    destination = boost::asio::ip::udp::endpoint(boost::asio::ip::make_address(host), port);
    socket.open(boost::asio::ip::udp::v4());
    socket.non_blocking(true);
    worker = std::thread(&TelemetrySender::sendLoop, this);
}

template <size_t DOF>
TelemetrySender<DOF>::~TelemetrySender() {
    if (worker.joinable()) {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopping = true;
        }
        condition.notify_one();
        worker.join();
    }
}

template <size_t DOF>
void TelemetrySender<DOF>::send(const StateTelemetryPacket<DOF>& packet) {
    if (!worker.joinable()) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex);
        pending = packet;
        has_pending = true;
    }
    condition.notify_one();
}

template <size_t DOF>
void TelemetrySender<DOF>::sendLoop() {
    for (;;) {
        StateTelemetryPacket<DOF> packet;
        {
            std::unique_lock<std::mutex> lock(mutex);
            condition.wait(lock, [this] { return stopping || has_pending; });
            if (stopping) {
                return;
            }
            packet = pending;
            has_pending = false;
        }
        boost::system::error_code error;
        socket.send_to(boost::asio::buffer(&packet, sizeof(packet)), destination, 0, error);
    }
}

template class TelemetrySender<7>;
