// C ABI implementation over `external/udp_rtp`. See include/eo_net_bridge.h.
//
// Nothing here throws across the ABI. Every entry point is wrapped so that a
// bad_alloc or an unexpected exception becomes EO_NET_ERR_INTERNAL with a
// recorded message rather than unwinding into CPython through ctypes.

#include "eo_net_bridge.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include "udp_rtp/net/udp_receiver.hpp"
#include "udp_rtp/net/udp_sender.hpp"
#include "udp_rtp/rtp/rfc4175_packetizer.hpp"
#include "udp_rtp/rtp/rfc4175_receiver.hpp"
#include "udp_rtp/rtp/rfc4175_udp.hpp"
#include "udp_rtp/sdp/sdp.hpp"
#include "udp_rtp/video/frame.hpp"
#include "udp_rtp/video/video_stream_format.hpp"

#include "color_convert.hpp"

namespace {

// Per-thread, because handles are per-thread (see the header's threading
// contract). A shared buffer would race between the three camera workers.
thread_local std::string g_last_error;

void set_error(std::string message) noexcept {
    try {
        g_last_error = std::move(message);
    } catch (...) {
        // A failure to record a failure must not itself propagate.
    }
}

void clear_error() noexcept {
    try {
        g_last_error.clear();
    } catch (...) {
    }
}

std::string describe(const udp_rtp::error& error_value) {
    std::string text(udp_rtp::error_name(error_value.code));
    if (error_value.platform_code != 0) {
        text += " (platform errno " + std::to_string(error_value.platform_code) + ")";
    }
    return text;
}

// Maps a library error onto the ABI status, so a caller can distinguish a
// timeout from a real failure without parsing text.
int status_for(const udp_rtp::error& error_value, const int fallback) noexcept {
    switch (error_value.code) {
        case udp_rtp::error_code::timeout:
            return EO_NET_ERR_TIMEOUT;
        case udp_rtp::error_code::would_block:
            return EO_NET_ERR_WOULD_BLOCK;
        case udp_rtp::error_code::truncated:
            return EO_NET_ERR_TRUNCATED;
        case udp_rtp::error_code::invalid_argument:
        case udp_rtp::error_code::invalid_endpoint:
            return EO_NET_ERR_INVALID_ARGUMENT;
        case udp_rtp::error_code::buffer_too_small:
            return EO_NET_ERR_BUFFER_TOO_SMALL;
        default:
            return fallback;
    }
}

udp_rtp::net::endpoint make_endpoint(const char* host, const std::uint16_t port) {
    udp_rtp::net::endpoint result;
    result.family = udp_rtp::net::address_family::ipv4;
    result.address = host == nullptr ? "" : host;
    result.port = port;
    return result;
}

// Counts what the packetizer emitted so the shim can track the RTP sequence
// number without the packetizer exposing it. See `send_frame`.
class counting_udp_sink final : public udp_rtp::rtp::packet_sink {
public:
    explicit counting_udp_sink(udp_rtp::net::udp_sender& sender) noexcept
        : sender_(sender) {}

    [[nodiscard]] udp_rtp::result<void> emit(
        std::span<const std::byte> packet) noexcept override {
        const auto sent = sender_.send(packet);
        if (!sent) {
            ++errors;
            return udp_rtp::result<void>::failure(sent.error_value);
        }
        ++packets;
        bytes += sent.bytes_sent;
        return udp_rtp::result<void>::success();
    }

    std::uint64_t packets{0};
    std::uint64_t bytes{0};
    std::uint64_t errors{0};

private:
    udp_rtp::net::udp_sender& sender_;
};

} // namespace

// ---------------------------------------------------------------------------
// RFC 4175 video sender
// ---------------------------------------------------------------------------

struct eo_rtp_video_sender {
    udp_rtp::net::udp_sender socket;
    udp_rtp::rtp::rfc4175_packetizer packetizer;
    udp_rtp::rtp::rfc4175_packetizer_config packetizer_config;
    udp_rtp::video::video_stream_format format;
    std::vector<std::uint8_t> yuyv;      // reused every frame; never reallocated
    std::uint16_t media_port{0};

    // Mirror of the packetizer's private timestamp accumulator. The packetizer
    // advances by rtp_clock_rate * fps_den / fps_num after each frame; tracking
    // the identical rational arithmetic here lets `send_frame` detect the moment
    // a dropped frame makes that advance disagree with simulation time.
    std::uint32_t expected_timestamp{0};
    std::uint64_t timestamp_numerator{0};
    std::uint32_t timestamp_denominator{1};
    std::uint64_t timestamp_remainder{0};
    std::uint32_t next_sequence{0};
    bool primed{false};

    eo_rtp_video_stats stats{};

    void advance_expected() noexcept {
        timestamp_remainder += timestamp_numerator;
        const auto delta = timestamp_remainder / timestamp_denominator;
        timestamp_remainder %= timestamp_denominator;
        expected_timestamp += static_cast<std::uint32_t>(delta);
    }
};

EO_NET_API const char* eo_net_status_name(const int status) {
    switch (status) {
        case EO_NET_OK: return "ok";
        case EO_NET_ERR_INVALID_ARGUMENT: return "invalid_argument";
        case EO_NET_ERR_OPEN_FAILED: return "open_failed";
        case EO_NET_ERR_SEND_FAILED: return "send_failed";
        case EO_NET_ERR_RECEIVE_FAILED: return "receive_failed";
        case EO_NET_ERR_PACKETIZE_FAILED: return "packetize_failed";
        case EO_NET_ERR_UNSUPPORTED_FORMAT: return "unsupported_format";
        case EO_NET_ERR_BUFFER_TOO_SMALL: return "buffer_too_small";
        case EO_NET_ERR_TIMEOUT: return "timeout";
        case EO_NET_ERR_WOULD_BLOCK: return "would_block";
        case EO_NET_ERR_TRUNCATED: return "truncated";
        case EO_NET_ERR_SDP_FAILED: return "sdp_failed";
        case EO_NET_ERR_INTERNAL: return "internal_error";
        default: return "unknown_status";
    }
}

EO_NET_API const char* eo_net_last_error(void) {
    return g_last_error.c_str();
}

EO_NET_API eo_rtp_video_sender* eo_rtp_video_sender_create(
    const eo_rtp_video_sender_config* config, int* status) {
    const auto fail = [status](const int code, std::string message) -> eo_rtp_video_sender* {
        set_error(std::move(message));
        if (status != nullptr) {
            *status = code;
        }
        return nullptr;
    };
    if (config == nullptr || config->host == nullptr) {
        return fail(EO_NET_ERR_INVALID_ARGUMENT, "config and config->host must not be null.");
    }
    if (config->width == 0U || config->height == 0U || (config->width % 2U) != 0U) {
        return fail(EO_NET_ERR_INVALID_ARGUMENT,
                    "width must be even and nonzero and height must be nonzero: a YUYV 4:2:2 "
                    "pgroup covers exactly two pixels.");
    }
    if (config->fps_numerator == 0U || config->fps_denominator == 0U ||
        config->rtp_clock_rate == 0U) {
        return fail(EO_NET_ERR_INVALID_ARGUMENT,
                    "fps_numerator, fps_denominator and rtp_clock_rate must all be nonzero.");
    }
    if (config->payload_type > 127U) {
        return fail(EO_NET_ERR_INVALID_ARGUMENT, "payload_type must be 0..127.");
    }

    try {
        auto sender = std::make_unique<eo_rtp_video_sender>();
        sender->media_port = config->port;

        sender->format.width = config->width;
        sender->format.height = config->height;
        sender->format.frame_rate = {config->fps_numerator, config->fps_denominator};
        sender->format.format = udp_rtp::video::pixel_format::yuyv_422_8;
        sender->format.scanning = udp_rtp::video::scan_mode::progressive;
        sender->format.rtp_clock_rate = config->rtp_clock_rate;
        sender->format.line_numbering =
            udp_rtp::video::line_numbering_mode::zero_based_active_raster;
        // Declared, not merely assumed: the converter uses full-range BT.601 so
        // Camera 1's luma shares a scale with the Camera 2/3 mono streams.
        sender->format.configured_colorimetry = udp_rtp::video::colorimetry::bt601_5;

        const auto valid = udp_rtp::video::validate_video_stream_format(sender->format);
        if (!valid) {
            return fail(EO_NET_ERR_UNSUPPORTED_FORMAT,
                        "video_stream_format rejected: " + describe(valid.error_value()));
        }

        sender->yuyv.assign(static_cast<std::size_t>(config->width) *
                            static_cast<std::size_t>(config->height) * 2U, 0U);

        udp_rtp::net::udp_sender_config socket_config;
        socket_config.destination = make_endpoint(config->host, config->port);
        socket_config.connect_to_destination = config->connect_to_destination != 0U;
        socket_config.socket.path_mtu_bytes =
            config->path_mtu_bytes == 0U ? 1500U : config->path_mtu_bytes;
        socket_config.socket.send_buffer_bytes = config->send_buffer_bytes;
        socket_config.socket.fragmentation =
            udp_rtp::net::fragmentation_policy::avoid_ip_fragmentation;
        const auto opened = sender->socket.open(socket_config);
        if (!opened) {
            return fail(EO_NET_ERR_OPEN_FAILED,
                        "udp_sender.open to " + std::string(config->host) + ":" +
                            std::to_string(config->port) + " failed: " +
                            describe(opened.error_value()));
        }

        sender->packetizer_config.payload_type = config->payload_type;
        sender->packetizer_config.ssrc = config->ssrc;
        sender->packetizer_config.initial_extended_sequence_number = 0U;
        sender->packetizer_config.initial_timestamp = 0U;
        sender->packetizer_config.packet_size.family =
            udp_rtp::net::address_family::ipv4;
        sender->packetizer_config.packet_size.path_mtu_bytes =
            socket_config.socket.path_mtu_bytes;
        sender->packetizer_config.packet_size.fragmentation =
            udp_rtp::net::fragmentation_policy::avoid_ip_fragmentation;

        const auto configured =
            sender->packetizer.configure(sender->packetizer_config, sender->format);
        if (!configured) {
            return fail(EO_NET_ERR_UNSUPPORTED_FORMAT,
                        "rfc4175_packetizer.configure failed: " +
                            describe(configured.error_value()));
        }

        sender->timestamp_numerator = static_cast<std::uint64_t>(config->rtp_clock_rate) *
                                      static_cast<std::uint64_t>(config->fps_denominator);
        sender->timestamp_denominator = config->fps_numerator;
        sender->timestamp_remainder = 0U;
        sender->expected_timestamp = 0U;
        sender->next_sequence = 0U;

        clear_error();
        if (status != nullptr) {
            *status = EO_NET_OK;
        }
        return sender.release();
    } catch (const std::exception& error) {
        return fail(EO_NET_ERR_INTERNAL,
                    std::string("eo_rtp_video_sender_create: ") + error.what());
    } catch (...) {
        return fail(EO_NET_ERR_INTERNAL, "eo_rtp_video_sender_create: unknown exception.");
    }
}

EO_NET_API int eo_rtp_video_sender_send_frame(
    eo_rtp_video_sender* sender, const void* data, const size_t bytes,
    const int source_format, const std::uint32_t rtp_timestamp) {
    if (sender == nullptr || data == nullptr) {
        set_error("sender and data must not be null.");
        return EO_NET_ERR_INVALID_ARGUMENT;
    }
    try {
        const auto width = static_cast<std::size_t>(sender->format.width);
        const auto height = static_cast<std::size_t>(sender->format.height);
        const std::size_t pixels = width * height;
        const auto* source = static_cast<const std::uint8_t*>(data);

        std::size_t expected_bytes = 0;
        switch (source_format) {
            case EO_NET_SOURCE_BGRA8_COLOR:
            case EO_NET_SOURCE_BGRA8_MONO:
                expected_bytes = pixels * eo_net::kBgraBytesPerPixel;
                break;
            case EO_NET_SOURCE_GRAY8:
                expected_bytes = pixels;
                break;
            case EO_NET_SOURCE_YUYV422:
                expected_bytes = pixels * 2U;
                break;
            default:
                set_error("unknown source_format " + std::to_string(source_format) + ".");
                return EO_NET_ERR_UNSUPPORTED_FORMAT;
        }
        if (bytes != expected_bytes) {
            set_error("frame is " + std::to_string(bytes) + " bytes, expected " +
                      std::to_string(expected_bytes) + " for " + std::to_string(width) + "x" +
                      std::to_string(height) + " source_format " +
                      std::to_string(source_format) + ".");
            return EO_NET_ERR_INVALID_ARGUMENT;
        }

        switch (source_format) {
            case EO_NET_SOURCE_BGRA8_COLOR:
                eo_net::bgra_to_yuyv_color(source, sender->yuyv.data(), width, height);
                break;
            case EO_NET_SOURCE_BGRA8_MONO:
                eo_net::bgra_to_yuyv_mono(source, sender->yuyv.data(), width, height);
                break;
            case EO_NET_SOURCE_GRAY8:
                eo_net::gray8_to_yuyv(source, sender->yuyv.data(), width, height);
                break;
            case EO_NET_SOURCE_YUYV422:
                std::memcpy(sender->yuyv.data(), source, bytes);
                break;
            default:
                return EO_NET_ERR_UNSUPPORTED_FORMAT;   // already rejected above
        }

        // Re-anchor the packetizer whenever its internal advance disagrees with
        // the simulation-time timestamp the caller supplied. On the first frame
        // this always fires, which is how the stream's epoch is established.
        if (!sender->primed || sender->expected_timestamp != rtp_timestamp) {
            auto resync_config = sender->packetizer_config;
            resync_config.initial_timestamp = rtp_timestamp;
            resync_config.initial_extended_sequence_number = sender->next_sequence;
            const auto reconfigured =
                sender->packetizer.configure(resync_config, sender->format);
            if (!reconfigured) {
                set_error("timestamp resync failed: " + describe(reconfigured.error_value()));
                return EO_NET_ERR_PACKETIZE_FAILED;
            }
            sender->expected_timestamp = rtp_timestamp;
            sender->timestamp_remainder = 0U;
            if (sender->primed) {
                ++sender->stats.timestamp_resyncs;
            }
            sender->primed = true;
        }

        udp_rtp::video::const_frame_view view;
        view.data = std::as_bytes(std::span<const std::uint8_t>{
            sender->yuyv.data(), sender->yuyv.size()});
        view.stride_bytes = width * 2U;
        view.format = sender->format;

        counting_udp_sink sink(sender->socket);
        const auto packetized = sender->packetizer.packetize(view, sink);
        sender->stats.packets_sent += sink.packets;
        sender->stats.bytes_sent += sink.bytes;
        sender->stats.send_errors += sink.errors;
        sender->next_sequence += static_cast<std::uint32_t>(sink.packets);
        if (!packetized) {
            set_error("packetize failed after " + std::to_string(sink.packets) +
                      " packets: " + describe(packetized.error_value()));
            // The packetizer advanced its timestamp only on success, but the
            // sequence number moved per emitted packet. Forcing a resync next
            // frame keeps both consistent after a partial send.
            sender->primed = false;
            return status_for(packetized.error_value(), EO_NET_ERR_PACKETIZE_FAILED);
        }

        sender->advance_expected();
        ++sender->stats.frames_sent;
        clear_error();
        return EO_NET_OK;
    } catch (const std::exception& error) {
        set_error(std::string("eo_rtp_video_sender_send_frame: ") + error.what());
        return EO_NET_ERR_INTERNAL;
    } catch (...) {
        set_error("eo_rtp_video_sender_send_frame: unknown exception.");
        return EO_NET_ERR_INTERNAL;
    }
}

EO_NET_API int eo_rtp_video_sender_sdp(
    eo_rtp_video_sender* sender, char* out, const size_t capacity, size_t* written) {
    if (sender == nullptr || out == nullptr) {
        set_error("sender and out must not be null.");
        return EO_NET_ERR_INVALID_ARGUMENT;
    }
    try {
        udp_rtp::sdp::session_description description;
        description.media_port = sender->media_port;
        description.payload_type = sender->packetizer_config.payload_type;
        description.format = sender->format;
        const auto generated = udp_rtp::sdp::generate(description);
        if (!generated) {
            set_error("sdp::generate failed: " + describe(generated.error_value()));
            return EO_NET_ERR_SDP_FAILED;
        }
        const std::string& text = generated.value();
        if (written != nullptr) {
            *written = text.size();
        }
        if (text.size() + 1U > capacity) {
            set_error("SDP needs " + std::to_string(text.size() + 1U) +
                      " bytes, buffer holds " + std::to_string(capacity) + ".");
            return EO_NET_ERR_BUFFER_TOO_SMALL;
        }
        std::memcpy(out, text.data(), text.size());
        out[text.size()] = '\0';
        clear_error();
        return EO_NET_OK;
    } catch (const std::exception& error) {
        set_error(std::string("eo_rtp_video_sender_sdp: ") + error.what());
        return EO_NET_ERR_INTERNAL;
    } catch (...) {
        set_error("eo_rtp_video_sender_sdp: unknown exception.");
        return EO_NET_ERR_INTERNAL;
    }
}

EO_NET_API int eo_rtp_video_sender_stats(
    eo_rtp_video_sender* sender, eo_rtp_video_stats* out) {
    if (sender == nullptr || out == nullptr) {
        set_error("sender and out must not be null.");
        return EO_NET_ERR_INVALID_ARGUMENT;
    }
    *out = sender->stats;
    return EO_NET_OK;
}

EO_NET_API void eo_rtp_video_sender_destroy(eo_rtp_video_sender* sender) {
    delete sender;
}

// ---------------------------------------------------------------------------
// RFC 4175 video receiver
// ---------------------------------------------------------------------------

struct eo_rtp_video_receiver;

class receiver_frame_sink final : public udp_rtp::rtp::frame_sink {
public:
    explicit receiver_frame_sink(eo_rtp_video_receiver& owner) noexcept : owner_(owner) {}

    [[nodiscard]] udp_rtp::result<void> deliver(
        const udp_rtp::rtp::received_video_frame& frame) noexcept override;

private:
    eo_rtp_video_receiver& owner_;
};

struct eo_rtp_video_receiver {
    udp_rtp::net::udp_receiver socket;
    udp_rtp::rtp::rfc4175_receiver receiver;
    std::vector<std::byte> packet_buffer;
    std::vector<std::uint8_t> delivered_frame;
    std::unique_ptr<receiver_frame_sink> sink;
    std::uint32_t delivered_timestamp{0};
    bool delivered_complete{false};
    bool delivered{false};
};

udp_rtp::result<void> receiver_frame_sink::deliver(
    const udp_rtp::rtp::received_video_frame& frame) noexcept {
    try {
        owner_.delivered_frame.resize(frame.frame.data.size());
        std::memcpy(owner_.delivered_frame.data(), frame.frame.data.data(),
                    frame.frame.data.size());
        owner_.delivered_timestamp = frame.timestamp;
        owner_.delivered_complete = frame.complete;
        owner_.delivered = true;
        return udp_rtp::result<void>::success();
    } catch (...) {
        return udp_rtp::result<void>::failure(
            udp_rtp::make_error(udp_rtp::error_code::platform_error));
    }
}

EO_NET_API eo_rtp_video_receiver* eo_rtp_video_receiver_create(
    const eo_rtp_video_receiver_config* config, int* status) {
    const auto fail = [status](const int code, std::string message) -> eo_rtp_video_receiver* {
        set_error(std::move(message));
        if (status != nullptr) {
            *status = code;
        }
        return nullptr;
    };
    if (config == nullptr || config->bind_host == nullptr) {
        return fail(EO_NET_ERR_INVALID_ARGUMENT, "config and config->bind_host must not be null.");
    }
    if (config->width == 0U || config->height == 0U || (config->width % 2U) != 0U ||
        config->fps_numerator == 0U || config->fps_denominator == 0U ||
        config->rtp_clock_rate == 0U || config->receive_timeout_ms == 0U ||
        config->incomplete_frame_timeout_ms == 0U) {
        return fail(EO_NET_ERR_INVALID_ARGUMENT,
                    "width must be nonzero and even; height, fps, RTP clock, receive timeout "
                    "and incomplete-frame timeout must be nonzero.");
    }
    if (config->payload_type > 127U) {
        return fail(EO_NET_ERR_INVALID_ARGUMENT, "payload_type must be 0..127.");
    }
    try {
        auto result = std::make_unique<eo_rtp_video_receiver>();
        udp_rtp::video::video_stream_format format;
        format.width = config->width;
        format.height = config->height;
        format.frame_rate = {config->fps_numerator, config->fps_denominator};
        format.format = udp_rtp::video::pixel_format::yuyv_422_8;
        format.scanning = udp_rtp::video::scan_mode::progressive;
        format.rtp_clock_rate = config->rtp_clock_rate;
        format.line_numbering = udp_rtp::video::line_numbering_mode::zero_based_active_raster;
        format.configured_colorimetry = udp_rtp::video::colorimetry::bt601_5;
        const auto valid = udp_rtp::video::validate_video_stream_format(format);
        if (!valid) {
            return fail(EO_NET_ERR_UNSUPPORTED_FORMAT,
                        "video_stream_format rejected: " + describe(valid.error_value()));
        }

        udp_rtp::rtp::rfc4175_receiver_config receiver_config;
        receiver_config.payload_type = config->payload_type;
        if (config->expected_ssrc != 0U) {
            receiver_config.expected_ssrc = config->expected_ssrc;
        }
        receiver_config.format = format;
        receiver_config.reorder_window_packets = config->reorder_window_packets == 0U
            ? 256U : config->reorder_window_packets;
        receiver_config.max_in_progress_frames = config->max_in_progress_frames == 0U
            ? 2U : config->max_in_progress_frames;
        receiver_config.incomplete_frame_timeout = std::chrono::milliseconds(
            static_cast<long long>(config->incomplete_frame_timeout_ms));
        receiver_config.incomplete_policy =
            udp_rtp::rtp::incomplete_frame_policy::deliver_with_missing_regions;
        const auto configured = result->receiver.configure(receiver_config);
        if (!configured) {
            return fail(EO_NET_ERR_UNSUPPORTED_FORMAT,
                        "rfc4175_receiver.configure failed: " +
                        describe(configured.error_value()));
        }

        udp_rtp::net::udp_receiver_config socket_config;
        socket_config.local_endpoint = make_endpoint(config->bind_host, config->port);
        socket_config.report_source_endpoint = false;
        socket_config.socket.receive_buffer_bytes = config->receive_buffer_bytes;
        socket_config.socket.receive_wait.mode = udp_rtp::net::wait_mode::timeout;
        socket_config.socket.receive_wait.timeout = std::chrono::milliseconds(
            static_cast<long long>(config->receive_timeout_ms));
        const auto opened = result->socket.open(socket_config);
        if (!opened) {
            return fail(EO_NET_ERR_OPEN_FAILED,
                        "video receiver UDP socket on " + std::string(config->bind_host) + ":" +
                        std::to_string(config->port) + " failed: " + describe(opened.error_value()));
        }
        result->packet_buffer.resize(65'507U);
        result->delivered_frame.reserve(static_cast<std::size_t>(config->width) *
                                        static_cast<std::size_t>(config->height) * 2U);
        result->sink = std::make_unique<receiver_frame_sink>(*result);
        clear_error();
        if (status != nullptr) {
            *status = EO_NET_OK;
        }
        return result.release();
    } catch (const std::exception& error) {
        return fail(EO_NET_ERR_INTERNAL,
                    std::string("eo_rtp_video_receiver_create: ") + error.what());
    } catch (...) {
        return fail(EO_NET_ERR_INTERNAL, "eo_rtp_video_receiver_create: unknown exception.");
    }
}

EO_NET_API int eo_rtp_video_receiver_receive_frame(
    eo_rtp_video_receiver* receiver, void* out, const size_t capacity,
    size_t* written, std::uint32_t* rtp_timestamp, std::uint8_t* complete) {
    if (receiver == nullptr || out == nullptr || written == nullptr || rtp_timestamp == nullptr ||
        complete == nullptr) {
        set_error("receiver, out, written, rtp_timestamp and complete must not be null.");
        return EO_NET_ERR_INVALID_ARGUMENT;
    }
    *written = 0U;
    *rtp_timestamp = 0U;
    *complete = 0U;
    receiver->delivered = false;
    try {
        for (;;) {
            const auto received = udp_rtp::rtp::receive_rfc4175_udp_packet(
                receiver->socket, receiver->packet_buffer, receiver->receiver, *receiver->sink);
            if (!received) {
                const int status = status_for(received.error_value(), EO_NET_ERR_RECEIVE_FAILED);
                if (status != EO_NET_ERR_TIMEOUT && status != EO_NET_ERR_WOULD_BLOCK) {
                    set_error("RTP receive failed: " + describe(received.error_value()));
                }
                return status;
            }
            const auto expired = udp_rtp::rtp::expire_rfc4175_udp_frames(
                receiver->receiver, *receiver->sink);
            if (!expired) {
                set_error("RTP frame expiry failed: " + describe(expired.error_value()));
                return status_for(expired.error_value(), EO_NET_ERR_RECEIVE_FAILED);
            }
            if (!receiver->delivered) {
                continue;
            }
            if (capacity < receiver->delivered_frame.size()) {
                set_error("output buffer holds " + std::to_string(capacity) +
                          " bytes, received frame needs " +
                          std::to_string(receiver->delivered_frame.size()) + ".");
                return EO_NET_ERR_BUFFER_TOO_SMALL;
            }
            std::memcpy(out, receiver->delivered_frame.data(), receiver->delivered_frame.size());
            *written = receiver->delivered_frame.size();
            *rtp_timestamp = receiver->delivered_timestamp;
            *complete = receiver->delivered_complete ? 1U : 0U;
            clear_error();
            return EO_NET_OK;
        }
    } catch (const std::exception& error) {
        set_error(std::string("eo_rtp_video_receiver_receive_frame: ") + error.what());
        return EO_NET_ERR_INTERNAL;
    } catch (...) {
        set_error("eo_rtp_video_receiver_receive_frame: unknown exception.");
        return EO_NET_ERR_INTERNAL;
    }
}

EO_NET_API int eo_rtp_video_receiver_get_stats(
    eo_rtp_video_receiver* receiver, eo_rtp_video_receiver_stats* out) {
    if (receiver == nullptr || out == nullptr) {
        set_error("receiver and out must not be null.");
        return EO_NET_ERR_INVALID_ARGUMENT;
    }
    const auto udp = receiver->socket.counters();
    const auto rtp = receiver->receiver.statistics();
    out->udp_packets = udp.packets;
    out->udp_bytes = udp.bytes;
    out->udp_errors = udp.errors;
    out->packets_accepted = rtp.packets_accepted;
    out->malformed_packets = rtp.malformed_packets;
    out->unexpected_payload_type_packets = rtp.unexpected_payload_type_packets;
    out->unexpected_ssrc_packets = rtp.unexpected_ssrc_packets;
    out->duplicate_packets = rtp.duplicate_packets;
    out->reordered_packets = rtp.reordered_packets;
    out->lost_packets = rtp.lost_packets;
    out->stale_packets = rtp.stale_packets;
    out->frames_complete = rtp.frames_complete;
    out->frames_incomplete = rtp.frames_incomplete;
    out->frames_dropped = rtp.frames_dropped;
    out->frames_expired = rtp.frames_expired;
    out->frames_evicted = rtp.frames_evicted;
    return EO_NET_OK;
}

EO_NET_API void eo_rtp_video_receiver_destroy(eo_rtp_video_receiver* receiver) {
    delete receiver;
}

// ---------------------------------------------------------------------------
// Plain UDP sender
// ---------------------------------------------------------------------------

struct eo_udp_sender {
    udp_rtp::net::udp_sender socket;
};

EO_NET_API eo_udp_sender* eo_udp_sender_create(
    const char* host, const std::uint16_t port, const std::uint32_t path_mtu_bytes,
    const std::uint32_t send_buffer_bytes, const std::uint8_t connect_to_destination,
    int* status) {
    const auto fail = [status](const int code, std::string message) -> eo_udp_sender* {
        set_error(std::move(message));
        if (status != nullptr) {
            *status = code;
        }
        return nullptr;
    };
    if (host == nullptr) {
        return fail(EO_NET_ERR_INVALID_ARGUMENT, "host must not be null.");
    }
    try {
        auto sender = std::make_unique<eo_udp_sender>();
        udp_rtp::net::udp_sender_config config;
        config.destination = make_endpoint(host, port);
        config.connect_to_destination = connect_to_destination != 0U;
        config.socket.path_mtu_bytes = path_mtu_bytes == 0U ? 1500U : path_mtu_bytes;
        config.socket.send_buffer_bytes = send_buffer_bytes;
        config.socket.fragmentation =
            udp_rtp::net::fragmentation_policy::avoid_ip_fragmentation;
        const auto opened = sender->socket.open(config);
        if (!opened) {
            return fail(EO_NET_ERR_OPEN_FAILED,
                        "udp_sender.open to " + std::string(host) + ":" +
                            std::to_string(port) + " failed: " +
                            describe(opened.error_value()));
        }
        clear_error();
        if (status != nullptr) {
            *status = EO_NET_OK;
        }
        return sender.release();
    } catch (const std::exception& error) {
        return fail(EO_NET_ERR_INTERNAL, std::string("eo_udp_sender_create: ") + error.what());
    } catch (...) {
        return fail(EO_NET_ERR_INTERNAL, "eo_udp_sender_create: unknown exception.");
    }
}

EO_NET_API int eo_udp_sender_send(
    eo_udp_sender* sender, const void* data, const size_t bytes) {
    if (sender == nullptr || data == nullptr) {
        set_error("sender and data must not be null.");
        return EO_NET_ERR_INVALID_ARGUMENT;
    }
    const auto sent = sender->socket.send(std::as_bytes(
        std::span<const std::uint8_t>{static_cast<const std::uint8_t*>(data), bytes}));
    if (!sent) {
        set_error("udp send of " + std::to_string(bytes) +
                  " bytes failed: " + describe(sent.error_value));
        return status_for(sent.error_value, EO_NET_ERR_SEND_FAILED);
    }
    clear_error();
    return EO_NET_OK;
}

EO_NET_API int eo_udp_sender_stats(eo_udp_sender* sender, eo_udp_stats* out) {
    if (sender == nullptr || out == nullptr) {
        set_error("sender and out must not be null.");
        return EO_NET_ERR_INVALID_ARGUMENT;
    }
    const auto counters = sender->socket.counters();
    out->packets = counters.packets;
    out->bytes = counters.bytes;
    out->errors = counters.errors;
    return EO_NET_OK;
}

EO_NET_API void eo_udp_sender_destroy(eo_udp_sender* sender) {
    delete sender;
}

// ---------------------------------------------------------------------------
// UDP receiver
// ---------------------------------------------------------------------------

struct eo_udp_receiver {
    udp_rtp::net::udp_receiver socket;
};

EO_NET_API eo_udp_receiver* eo_udp_receiver_create(
    const char* bind_host, const std::uint16_t port,
    const std::uint32_t receive_buffer_bytes, const std::uint32_t receive_timeout_ms,
    int* status) {
    const auto fail = [status](const int code, std::string message) -> eo_udp_receiver* {
        set_error(std::move(message));
        if (status != nullptr) {
            *status = code;
        }
        return nullptr;
    };
    if (bind_host == nullptr) {
        return fail(EO_NET_ERR_INVALID_ARGUMENT, "bind_host must not be null.");
    }
    if (receive_timeout_ms == 0U) {
        return fail(EO_NET_ERR_INVALID_ARGUMENT,
                    "receive_timeout_ms must be nonzero: an untimed blocking receive "
                    "cannot be shut down without closing the socket underneath it.");
    }
    try {
        auto receiver = std::make_unique<eo_udp_receiver>();
        udp_rtp::net::udp_receiver_config config;
        config.local_endpoint = make_endpoint(bind_host, port);
        config.report_source_endpoint = false;
        config.socket.receive_buffer_bytes = receive_buffer_bytes;
        config.socket.receive_wait.mode = udp_rtp::net::wait_mode::timeout;
        config.socket.receive_wait.timeout =
            std::chrono::milliseconds(static_cast<long long>(receive_timeout_ms));
        const auto opened = receiver->socket.open(config);
        if (!opened) {
            return fail(EO_NET_ERR_OPEN_FAILED,
                        "udp_receiver.open on " + std::string(bind_host) + ":" +
                            std::to_string(port) + " failed: " +
                            describe(opened.error_value()));
        }
        clear_error();
        if (status != nullptr) {
            *status = EO_NET_OK;
        }
        return receiver.release();
    } catch (const std::exception& error) {
        return fail(EO_NET_ERR_INTERNAL, std::string("eo_udp_receiver_create: ") + error.what());
    } catch (...) {
        return fail(EO_NET_ERR_INTERNAL, "eo_udp_receiver_create: unknown exception.");
    }
}

EO_NET_API int eo_udp_receiver_receive(
    eo_udp_receiver* receiver, void* buffer, const size_t capacity, size_t* received) {
    if (receiver == nullptr || buffer == nullptr || received == nullptr) {
        set_error("receiver, buffer and received must not be null.");
        return EO_NET_ERR_INVALID_ARGUMENT;
    }
    *received = 0;
    const auto result = receiver->socket.receive(
        std::as_writable_bytes(std::span<std::uint8_t>{
            static_cast<std::uint8_t*>(buffer), capacity}));
    if (!result) {
        const int status = status_for(result.error_value, EO_NET_ERR_RECEIVE_FAILED);
        if (status != EO_NET_ERR_TIMEOUT && status != EO_NET_ERR_WOULD_BLOCK) {
            set_error("udp receive failed: " + describe(result.error_value));
        }
        return status;
    }
    *received = result.bytes_received;
    clear_error();
    return EO_NET_OK;
}

EO_NET_API int eo_udp_receiver_stats(eo_udp_receiver* receiver, eo_udp_stats* out) {
    if (receiver == nullptr || out == nullptr) {
        set_error("receiver and out must not be null.");
        return EO_NET_ERR_INVALID_ARGUMENT;
    }
    const auto counters = receiver->socket.counters();
    out->packets = counters.packets;
    out->bytes = counters.bytes;
    out->errors = counters.errors;
    return EO_NET_OK;
}

EO_NET_API void eo_udp_receiver_destroy(eo_udp_receiver* receiver) {
    delete receiver;
}
