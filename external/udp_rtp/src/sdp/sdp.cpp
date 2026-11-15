#include "udp_rtp/sdp/sdp.hpp"

#include <cctype>
#include <cstdint>
#include <limits>
#include <new>
#include <optional>
#include <string>
#include <string_view>

namespace udp_rtp::sdp {
namespace {

[[nodiscard]] std::string_view trim(std::string_view value) noexcept {
    while (!value.empty() && std::isspace(
               static_cast<unsigned char>(value.front())) != 0) {
        value.remove_prefix(1);
    }
    while (!value.empty() && std::isspace(
               static_cast<unsigned char>(value.back())) != 0) {
        value.remove_suffix(1);
    }
    return value;
}

[[nodiscard]] bool equals_ignore_case(
    const std::string_view left,
    const std::string_view right) noexcept {
    if (left.size() != right.size()) {
        return false;
    }
    for (std::size_t index = 0; index < left.size(); ++index) {
        if (std::tolower(static_cast<unsigned char>(left[index])) !=
            std::tolower(static_cast<unsigned char>(right[index]))) {
            return false;
        }
    }
    return true;
}

[[nodiscard]] bool parse_u32(
    const std::string_view text,
    std::uint32_t& value) noexcept {
    if (text.empty()) {
        return false;
    }
    std::uint32_t parsed = 0;
    for (const char character : text) {
        if (character < '0' || character > '9') {
            return false;
        }
        const auto digit = static_cast<std::uint32_t>(character - '0');
        if (parsed > (std::numeric_limits<std::uint32_t>::max() - digit) /
                10U) {
            return false;
        }
        parsed = parsed * 10U + digit;
    }
    value = parsed;
    return true;
}

[[nodiscard]] bool parse_rate(
    const std::string_view text,
    video::rational_rate& rate) noexcept {
    const auto slash = text.find('/');
    if (slash == std::string_view::npos ||
        text.find('/', slash + 1U) != std::string_view::npos) {
        return false;
    }
    std::uint32_t numerator = 0;
    std::uint32_t denominator = 0;
    if (!parse_u32(trim(text.substr(0, slash)), numerator) ||
        !parse_u32(trim(text.substr(slash + 1U)), denominator) ||
        numerator == 0 || denominator == 0) {
        return false;
    }
    rate = {numerator, denominator};
    return true;
}

[[nodiscard]] bool parse_chroma_position(
    const std::string_view text,
    video::chroma_position& position) noexcept {
    const auto separator = text.find(':');
    if (separator == std::string_view::npos ||
        text.find(':', separator + 1U) != std::string_view::npos) {
        return false;
    }
    std::uint32_t cb = 0;
    std::uint32_t cr = 0;
    if (!parse_u32(trim(text.substr(0, separator)), cb) ||
        !parse_u32(trim(text.substr(separator + 1U)), cr) || cb > 8U ||
        cr > 8U) {
        return false;
    }
    position = {
        static_cast<std::uint8_t>(cb), static_cast<std::uint8_t>(cr)};
    return true;
}

[[nodiscard]] std::optional<video::colorimetry> parse_colorimetry(
    const std::string_view text) noexcept {
    if (equals_ignore_case(text, "BT601-5")) {
        return video::colorimetry::bt601_5;
    }
    if (equals_ignore_case(text, "BT709-2")) {
        return video::colorimetry::bt709_2;
    }
    if (equals_ignore_case(text, "SMPTE240M")) {
        return video::colorimetry::smpte240m;
    }
    return std::nullopt;
}

[[nodiscard]] std::string_view colorimetry_name(
    const video::colorimetry value) noexcept {
    switch (value) {
    case video::colorimetry::bt601_5:
        return "BT601-5";
    case video::colorimetry::bt709_2:
        return "BT709-2";
    case video::colorimetry::smpte240m:
        return "SMPTE240M";
    }
    return {};
}

[[nodiscard]] result<void> validate_description(
    const session_description& description) noexcept {
    if (description.media_port == 0 || description.payload_type < 96U) {
        return result<void>::failure(make_error(error_code::invalid_argument));
    }
    return video::validate_video_stream_format(description.format);
}

struct parsed_fields {
    std::optional<std::uint16_t> media_port;
    std::optional<std::uint8_t> media_payload_type;
    std::optional<std::uint8_t> rtpmap_payload_type;
    std::optional<std::uint32_t> clock_rate;
    std::optional<std::uint8_t> fmtp_payload_type;
    std::optional<std::uint16_t> width;
    std::optional<std::uint16_t> height;
    std::optional<std::uint8_t> depth;
    std::optional<video::rational_rate> frame_rate;
    std::optional<video::colorimetry> colorimetry;
    std::optional<video::chroma_position> chroma_position;
    bool saw_sampling{false};
    bool saw_video_media{false};
    bool saw_rtpmap{false};
    bool saw_fmtp{false};
    bool saw_framerate{false};
};

[[nodiscard]] result<void> set_once(
    std::optional<std::uint16_t>& destination,
    const std::uint16_t value) noexcept {
    if (destination.has_value()) {
        return result<void>::failure(make_error(error_code::malformed_packet));
    }
    destination = value;
    return result<void>::success();
}

template <typename value_type>
[[nodiscard]] result<void> set_once(
    std::optional<value_type>& destination,
    const value_type value) noexcept {
    if (destination.has_value()) {
        return result<void>::failure(make_error(error_code::malformed_packet));
    }
    destination = value;
    return result<void>::success();
}

[[nodiscard]] result<void> parse_media(
    const std::string_view value,
    parsed_fields& fields) noexcept {
    if (fields.saw_video_media) {
        return result<void>::failure(make_error(error_code::malformed_packet));
    }
    const auto first_space = value.find_first_of(" \t");
    if (first_space == std::string_view::npos ||
        !equals_ignore_case(trim(value.substr(0, first_space)), "video")) {
        return result<void>::failure(make_error(error_code::unsupported_feature));
    }
    const auto after_media = trim(value.substr(first_space + 1U));
    const auto second_space = after_media.find_first_of(" \t");
    if (second_space == std::string_view::npos) {
        return result<void>::failure(make_error(error_code::malformed_packet));
    }
    const auto port_text = trim(after_media.substr(0, second_space));
    const auto after_port = trim(after_media.substr(second_space + 1U));
    const auto third_space = after_port.find_first_of(" \t");
    if (third_space == std::string_view::npos ||
        !equals_ignore_case(trim(after_port.substr(0, third_space)), "RTP/AVP")) {
        return result<void>::failure(make_error(error_code::unsupported_feature));
    }
    const auto payload_text = trim(after_port.substr(third_space + 1U));
    if (payload_text.find_first_of(" \t") != std::string_view::npos) {
        return result<void>::failure(make_error(error_code::unsupported_feature));
    }
    std::uint32_t port = 0;
    std::uint32_t payload_type = 0;
    if (!parse_u32(port_text, port) || !parse_u32(payload_text, payload_type) ||
        port == 0 || port > std::numeric_limits<std::uint16_t>::max() ||
        payload_type < 96U || payload_type > 127U) {
        return result<void>::failure(make_error(error_code::invalid_argument));
    }
    fields.media_port = static_cast<std::uint16_t>(port);
    fields.media_payload_type = static_cast<std::uint8_t>(payload_type);
    fields.saw_video_media = true;
    return result<void>::success();
}

[[nodiscard]] result<void> parse_rtpmap(
    const std::string_view value,
    parsed_fields& fields) noexcept {
    if (fields.saw_rtpmap) {
        return result<void>::failure(make_error(error_code::malformed_packet));
    }
    const auto separator = value.find_first_of(" \t");
    if (separator == std::string_view::npos) {
        return result<void>::failure(make_error(error_code::malformed_packet));
    }
    std::uint32_t payload_type = 0;
    if (!parse_u32(trim(value.substr(0, separator)), payload_type) ||
        payload_type > 127U) {
        return result<void>::failure(make_error(error_code::invalid_argument));
    }
    const auto encoding = trim(value.substr(separator + 1U));
    const auto slash = encoding.find('/');
    if (slash == std::string_view::npos ||
        !equals_ignore_case(trim(encoding.substr(0, slash)), "raw")) {
        return result<void>::failure(make_error(error_code::unsupported_feature));
    }
    std::uint32_t clock_rate = 0;
    if (!parse_u32(trim(encoding.substr(slash + 1U)), clock_rate) ||
        clock_rate == 0) {
        return result<void>::failure(make_error(error_code::invalid_argument));
    }
    fields.rtpmap_payload_type = static_cast<std::uint8_t>(payload_type);
    fields.clock_rate = clock_rate;
    fields.saw_rtpmap = true;
    return result<void>::success();
}

[[nodiscard]] result<void> parse_fmtp(
    const std::string_view value,
    parsed_fields& fields) noexcept {
    if (fields.saw_fmtp) {
        return result<void>::failure(make_error(error_code::malformed_packet));
    }
    const auto separator = value.find_first_of(" \t");
    if (separator == std::string_view::npos) {
        return result<void>::failure(make_error(error_code::malformed_packet));
    }
    std::uint32_t payload_type = 0;
    if (!parse_u32(trim(value.substr(0, separator)), payload_type) ||
        payload_type > 127U) {
        return result<void>::failure(make_error(error_code::invalid_argument));
    }
    fields.fmtp_payload_type = static_cast<std::uint8_t>(payload_type);
    auto parameters = trim(value.substr(separator + 1U));
    while (!parameters.empty()) {
        const auto next = parameters.find(';');
        const auto parameter = trim(parameters.substr(0, next));
        if (parameter.empty()) {
            return result<void>::failure(make_error(error_code::malformed_packet));
        }
        const auto equals = parameter.find('=');
        if (equals == std::string_view::npos) {
            return result<void>::failure(make_error(error_code::malformed_packet));
        }
        const auto name = trim(parameter.substr(0, equals));
        const auto parameter_value = trim(parameter.substr(equals + 1U));
        if (parameter_value.empty()) {
            return result<void>::failure(make_error(error_code::malformed_packet));
        }

        if (equals_ignore_case(name, "sampling")) {
            if (fields.saw_sampling) {
                return result<void>::failure(make_error(error_code::malformed_packet));
            }
            if (parameter_value != "YCbCr-4:2:2") {
                return result<void>::failure(
                    make_error(error_code::unsupported_configuration));
            }
            fields.saw_sampling = true;
        } else if (equals_ignore_case(name, "width")) {
            std::uint32_t width = 0;
            if (!parse_u32(parameter_value, width) || width == 0 ||
                width > std::numeric_limits<std::uint16_t>::max()) {
                return result<void>::failure(make_error(error_code::invalid_argument));
            }
            const auto stored = set_once(
                fields.width, static_cast<std::uint16_t>(width));
            if (!stored) {
                return stored;
            }
        } else if (equals_ignore_case(name, "height")) {
            std::uint32_t height = 0;
            if (!parse_u32(parameter_value, height) || height == 0 ||
                height > std::numeric_limits<std::uint16_t>::max()) {
                return result<void>::failure(make_error(error_code::invalid_argument));
            }
            const auto stored = set_once(
                fields.height, static_cast<std::uint16_t>(height));
            if (!stored) {
                return stored;
            }
        } else if (equals_ignore_case(name, "depth")) {
            std::uint32_t depth = 0;
            if (!parse_u32(parameter_value, depth) || depth > 255U) {
                return result<void>::failure(make_error(error_code::invalid_argument));
            }
            const auto stored = set_once(
                fields.depth, static_cast<std::uint8_t>(depth));
            if (!stored) {
                return stored;
            }
        } else if (equals_ignore_case(name, "colorimetry")) {
            const auto colorimetry = parse_colorimetry(parameter_value);
            if (!colorimetry) {
                return result<void>::failure(
                    make_error(error_code::unsupported_configuration));
            }
            const auto stored = set_once(fields.colorimetry, *colorimetry);
            if (!stored) {
                return stored;
            }
        } else if (equals_ignore_case(name, "chroma-position")) {
            video::chroma_position position;
            if (!parse_chroma_position(parameter_value, position)) {
                return result<void>::failure(make_error(error_code::invalid_argument));
            }
            const auto stored = set_once(fields.chroma_position, position);
            if (!stored) {
                return stored;
            }
        }

        if (next == std::string_view::npos) {
            break;
        }
        parameters.remove_prefix(next + 1U);
    }
    fields.saw_fmtp = true;
    return result<void>::success();
}

[[nodiscard]] result<void> parse_framerate(
    const std::string_view value,
    parsed_fields& fields) noexcept {
    if (fields.saw_framerate) {
        return result<void>::failure(make_error(error_code::malformed_packet));
    }
    video::rational_rate rate;
    if (!parse_rate(trim(value), rate)) {
        return result<void>::failure(make_error(error_code::invalid_argument));
    }
    fields.frame_rate = rate;
    fields.saw_framerate = true;
    return result<void>::success();
}

} // namespace

result<std::string> generate(const session_description& description) {
    const auto validation = validate_description(description);
    if (!validation) {
        return result<std::string>::failure(validation.error_value());
    }

    try {
        const auto& format = description.format;
        std::string text;
        text.reserve(256);
        text += "v=0\r\n";
        text += "o=- 0 0 IN IP4 127.0.0.1\r\n";
        text += "s=udp_rtp RFC 4175 video\r\n";
        text += "t=0 0\r\n";
        text += "m=video ";
        text += std::to_string(description.media_port);
        text += " RTP/AVP ";
        text += std::to_string(description.payload_type);
        text += "\r\n";
        text += "a=rtpmap:";
        text += std::to_string(description.payload_type);
        text += " raw/";
        text += std::to_string(format.rtp_clock_rate);
        text += "\r\n";
        text += "a=fmtp:";
        text += std::to_string(description.payload_type);
        text += " sampling=YCbCr-4:2:2; width=";
        text += std::to_string(format.width);
        text += "; height=";
        text += std::to_string(format.height);
        text += "; depth=8";
        if (format.configured_colorimetry) {
            text += "; colorimetry=";
            text += colorimetry_name(*format.configured_colorimetry);
        }
        if (format.configured_chroma_position) {
            text += "; chroma-position=";
            text += std::to_string(format.configured_chroma_position->cb);
            text += ':';
            text += std::to_string(format.configured_chroma_position->cr);
        }
        text += "\r\n";
        text += "a=framerate:";
        text += std::to_string(format.frame_rate.numerator);
        text += '/';
        text += std::to_string(format.frame_rate.denominator);
        text += "\r\n";
        return result<std::string>::success(std::move(text));
    } catch (const std::bad_alloc&) {
        return result<std::string>::failure(make_error(error_code::platform_error));
    }
}

result<session_description> parse(const std::string_view text) noexcept {
    try {
        parsed_fields fields;
        std::size_t offset = 0;
        while (offset < text.size()) {
            const auto line_end = text.find('\n', offset);
            auto line = text.substr(
                offset,
                line_end == std::string_view::npos ? std::string_view::npos :
                    line_end - offset);
            if (!line.empty() && line.back() == '\r') {
                line.remove_suffix(1);
            }
            line = trim(line);
            if (!line.empty()) {
                if (line.size() < 2 || line[1] != '=') {
                    return result<session_description>::failure(
                        make_error(error_code::malformed_packet));
                }
                const auto value = trim(line.substr(2));
                result<void> parsed = result<void>::success();
                if (line[0] == 'm') {
                    parsed = parse_media(value, fields);
                } else if (line[0] == 'a') {
                    const auto colon = value.find(':');
                    const auto attribute = trim(value.substr(0, colon));
                    const auto attribute_value = colon == std::string_view::npos
                        ? std::string_view{}
                        : trim(value.substr(colon + 1U));
                    if (equals_ignore_case(attribute, "rtpmap")) {
                        parsed = parse_rtpmap(attribute_value, fields);
                    } else if (equals_ignore_case(attribute, "fmtp")) {
                        parsed = parse_fmtp(attribute_value, fields);
                    } else if (equals_ignore_case(attribute, "framerate")) {
                        parsed = parse_framerate(attribute_value, fields);
                    }
                }
                if (!parsed) {
                    return result<session_description>::failure(
                        parsed.error_value());
                }
            }
            if (line_end == std::string_view::npos) {
                break;
            }
            offset = line_end + 1U;
        }

        if (!fields.saw_video_media || !fields.saw_rtpmap || !fields.saw_fmtp ||
            !fields.saw_framerate || !fields.media_port ||
            !fields.media_payload_type || !fields.rtpmap_payload_type ||
            !fields.fmtp_payload_type || !fields.clock_rate || !fields.width ||
            !fields.height || !fields.depth || !fields.frame_rate ||
            !fields.saw_sampling ||
            *fields.media_payload_type != *fields.rtpmap_payload_type ||
            *fields.media_payload_type != *fields.fmtp_payload_type) {
            return result<session_description>::failure(
                make_error(error_code::malformed_packet));
        }
        if (*fields.depth != 8U) {
            return result<session_description>::failure(
                make_error(error_code::unsupported_configuration));
        }

        session_description description;
        description.media_port = *fields.media_port;
        description.payload_type = *fields.media_payload_type;
        description.format.width = *fields.width;
        description.format.height = *fields.height;
        description.format.frame_rate = *fields.frame_rate;
        description.format.rtp_clock_rate = *fields.clock_rate;
        description.format.configured_colorimetry = fields.colorimetry;
        description.format.configured_chroma_position = fields.chroma_position;
        const auto validation = validate_description(description);
        if (!validation) {
            return result<session_description>::failure(validation.error_value());
        }
        return result<session_description>::success(description);
    } catch (const std::bad_alloc&) {
        return result<session_description>::failure(
            make_error(error_code::platform_error));
    }
}

} // namespace udp_rtp::sdp
