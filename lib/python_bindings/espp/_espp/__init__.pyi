from __future__ import annotations
import collections.abc
import datetime
import os
import typing
import typing_extensions
from . import stream_frame
from . import wdi
from . import linkage
from . import collision
from . import render2d
from . import lcars
from . import png
from . import gltf
from . import render3d
__all__: list[str] = ['AxisAngle_double', 'AxisAngle_float', 'BaseComponent', 'Battery', 'BatteryLion', 'BatteryLipo', 'Bezier_espp_Vector2f', 'Cobs', 'CobsStreamDecoder', 'CobsStreamEncoder', 'ControlLoop', 'DiffDriveKinematics', 'DiffDriveOdometry', 'DifferentialDrive', 'Dispatcher', 'Dscp', 'Error', 'EulerAngles_double', 'EulerAngles_float', 'EventManager', 'FiveBar', 'FiveBarWorkspace', 'FiveBarWorkspacef', 'FiveBarf', 'FourBar', 'FourBarWorkspace', 'FourBarWorkspacef', 'FourBarf', 'FtpServer', 'Gaussian', 'GenericDepacketizer', 'GenericPacketizer', 'H264Depacketizer', 'H264Packetizer', 'HanAdrcFirstOrder', 'HanAdrcSecondOrder', 'HanTrackingDifferentiator', 'Hsv', 'JointMap', 'JointMapf', 'Joystick', 'JpegFrame', 'JpegHeader', 'LinearAdrcFirstOrder', 'LinearAdrcSecondOrder', 'Logger', 'LowpassFilter', 'MediaType', 'MjpegDepacketizer', 'MjpegPacketizer', 'Ndef', 'OdriveNative', 'OdriveStreamDeframer', 'OmniDriveKinematics3', 'OmniDriveKinematics4', 'Pid', 'PlanarOdometry', 'Plant', 'Pose2d', 'Pose2f', 'QosBand', 'Quaternion_double', 'Quaternion_float', 'RangeMapper_float', 'RangeMapper_int', 'Rgb', 'RtcpPacket', 'RtpDepacketizer', 'RtpJpegPacket', 'RtpPacket', 'RtpPacketizer', 'RtpPayloadChunk', 'RtpsParticipant', 'RtspClient', 'RtspServer', 'RtspSession', 'SimpleLowpassFilter', 'Socket', 'SocketReactor', 'SwingTwist_double', 'SwingTwist_float', 'Task', 'TcpSocket', 'ThreadPool', 'Timer', 'TrajectoryPlanner', 'Twist2d', 'Twist2f64', 'UdpSocket', 'Vector2d_float', 'Vector2d_int', 'Vector3d_double', 'Vector3d_float', 'angle_difference', 'collision', 'cube', 'deg_to_rad', 'dscp_to_tos', 'fast_cos', 'fast_inv_sqrt', 'fast_ln', 'fast_sin', 'gltf', 'inv_lerp', 'lcars', 'lerp', 'linkage', 'odrive_crc16', 'odrive_crc8', 'odrive_stream_frame', 'piecewise_linear', 'png', 'rad_to_deg', 'render2d', 'render3d', 'round', 'sgn', 'square', 'stream_frame', 'unwrap_angle', 'wdi', 'wrap_angle', 'wrap_angle_positive']
class Error:
    def __bool__(self) -> bool:
        ...
    def __init__(self) -> None:
        ...
    def __repr__(self) -> str:
        ...
class Logger:
    """
    *
     * @brief Logger provides a wrapper around nicer / more robust formatting than
     * standard ESP_LOG* macros with the ability to change the log level at
     * run-time. Logger currently is a light wrapper around libfmt (future
     * std::format).
     *
     * To save on code size, the logger has the ability to be compiled out based on
     * the log level set in the sdkconfig. This means that if the log level is set to
     * ERROR, all debug, info, and warn logs will be compiled out. This is done by
     * checking the log level at compile time and only compiling in the functions
     * that are needed.
     *
     * The logger can also be compiled with support for cursor commands. This allows
     * the logger to move the cursor up, down, clear the line, clear the screen, and
     * move the cursor to a specific position. This can be useful for creating
     * various types of interactive output or to maintian context with long-running
     * logs.
     *
     * \\section logger_ex1 Basic Example
     * \\snippet logger_example.cpp Logger example
     * \\section logger_ex2 Threaded Logging and Verbosity Example
     * \\snippet logger_example.cpp MultiLogger example
     * \\section logger_ex3 Cursor Commands Example
     * \\snippet logger_example.cpp Cursor Commands example
    """
    class Verbosity:
        """
        *
           *   Verbosity levels for the logger, in order of increasing priority.
        
        
        Members:
        
          debug : *< Debug level verbosity.
        
          info : *< Info level verbosity.
        
          warn : *< Warn level verbosity.
        
          error : *< Error level verbosity.
        
          none : *< No verbosity - logger will not print anything.
        """
        __members__: typing.ClassVar[dict[str, Logger.Verbosity]]
        debug: typing.ClassVar[Logger.Verbosity]
        error: typing.ClassVar[Logger.Verbosity]
        info: typing.ClassVar[Logger.Verbosity]
        none: typing.ClassVar[Logger.Verbosity]
        warn: typing.ClassVar[Logger.Verbosity]
        @typing.overload
        def __eq__(self, other: Logger.Verbosity) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Logger.Verbosity) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Logger.Verbosity) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Logger.Verbosity) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Logger.Verbosity) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Logger.Verbosity) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class Config:
        """
        *
           * @brief Configuration struct for the logger.
        """
        def __init__(self, tag: str = '', include_time: bool = True, rate_limit: datetime.timedelta = ..., level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def include_time(self) -> bool:
            """
            *< Include the time in the log.
            """
        @include_time.setter
        def include_time(self, arg0: bool) -> None:
            ...
        @property
        def level(self) -> Logger.Verbosity:
            """
            *< The verbosity level for the logger.
            """
        @level.setter
        def level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def rate_limit(self) -> datetime.timedelta:
            """
            *< The rate limit for the logger. Optional, if <= 0 no rate limit. @note Only calls that have _rate_limited suffixed will be rate limited.
            """
        @rate_limit.setter
        def rate_limit(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def tag(self) -> str:
            """
            *< The TAG that will be prepended to all logs.
            """
        @tag.setter
        def tag(self, arg0: str) -> None:
            ...
    @staticmethod
    def get_time() -> str:
        """
        *
           *   Get the current time in seconds since the start of the logging system.
           *   @return time in seconds since the start of the logging system.
        """
    def __init__(self, arg0: Logger.Config) -> None:
        ...
    def get_rate_limit(self) -> datetime.timedelta:
        """
        *
           * @brief Get the current rate limit for the logger.
           * @return The current rate limit.
        """
    def get_tag(self) -> str:
        """
        *
           * @brief Get the current tag for the logger.
           * @return A copy of the current tag. It is returned by value so that a
           *         concurrent set_tag() (with ESPP_LOGGER_MUTABLE_TAG) cannot
           *         invalidate it while the caller uses it.
        """
    def get_verbosity(self) -> Logger.Verbosity:
        """
        *
           * @brief Get the current verbosity for the logger.
           * @return The current verbosity level.
           * \\sa Logger::Verbosity
           *
        """
    def set_include_time(self, include_time: bool) -> None:
        """
        *
           * @brief Whether to include the time in the log.
           * @param include_time Whether to include the time in the log.
           * @note The time is in seconds since boot and is represented as a floating
           *       point number with precision to the millisecond.
        """
    def set_rate_limit(self, rate_limit: datetime.timedelta) -> None:
        """
        *
           * @brief Change the rate limit for the logger.
           * @param rate_limit The new rate limit.
           * @note Only calls that have _rate_limited suffixed will be rate limited.
        """
    def set_tag(self, tag: str) -> None:
        """
        *
           * @brief Change the tag for the logger.
           * @param tag The new tag.
           * @note Only with ESPP_LOGGER_MUTABLE_TAG (on ESP-IDF the
           *       CONFIG_ESPP_LOGGER_MUTABLE_TAG Kconfig option); otherwise set the
           *       tag in the Config.
        """
    def set_verbosity(self, level: Logger.Verbosity) -> None:
        """
        *
           * @brief Change the verbosity for the logger. \\sa Logger::Verbosity
           * @param level new verbosity level
        """
class BaseComponent:
    """
    / Base class for all components
    / Provides a logger and some basic logging configuration
    """
    def get_log_level(self) -> Logger.Verbosity:
        """
        / Get the log level for the logger
        / \\return The verbosity level of the logger
        / \\sa Logger::Verbosity
        / \\sa Logger::set_verbosity
        """
    def get_log_verbosity(self) -> Logger.Verbosity:
        """
        / Get the log verbosity for the logger
        / \\return The verbosity level of the logger
        / 
        ote This is a convenience method that calls get_log_level
        / \\sa get_log_level
        / \\sa Logger::Verbosity
        / \\sa Logger::get_verbosity
        """
    def get_name(self) -> str:
        """
        / Get the name of the component
        / \\return A copy of the name of the component
        / 
        ote This is the tag of the logger. It is returned by value so that a
        /       concurrent set_log_tag() cannot invalidate it.
        """
    def set_log_level(self, level: Logger.Verbosity) -> None:
        """
        / Set the log level for the logger
        / \\param level The verbosity level to use for the logger
        / \\sa Logger::Verbosity
        / \\sa Logger::set_verbosity
        """
    def set_log_rate_limit(self, rate_limit: datetime.timedelta) -> None:
        """
        / Set the rate limit for the logger
        / \\param rate_limit The rate limit to use for the logger
        / 
        ote Only calls to the logger that have _rate_limit suffix will be rate limited
        / \\sa Logger::set_rate_limit
        """
    def set_log_tag(self, tag: str) -> None:
        """
        / Set the tag for the logger
        / \\param tag The tag to use for the logger
        / 
        ote Only with ESPP_LOGGER_MUTABLE_TAG (on ESP-IDF the
        /       CONFIG_ESPP_LOGGER_MUTABLE_TAG Kconfig option); otherwise pass
        /       the tag to the constructor.
        """
    def set_log_verbosity(self, level: Logger.Verbosity) -> None:
        """
        / Set the log verbosity for the logger
        / \\param level The verbosity level to use for the logger
        / 
        ote This is a convenience method that calls set_log_level
        / \\sa set_log_level
        / \\sa Logger::Verbosity
        / \\sa Logger::set_verbosity
        """
class Cobs:
    """
    *
     * @brief COBS (Consistent Overhead Byte Stuffing) encoder/decoder
     *
     * Provides single-packet encoding and decoding using the COBS algorithm
     * with 0 as the delimiter.
     * COBS encoding can add at most ceil(n/254) + 1 bytes overhead, plus 1 byte
     * for the delimiter.
     * COBS changes the size of the packet by at least 1 byte, so it's not possible to encode in
     * place. MAX_BLOCK_SIZE = 254 is the maximum number of non-zero bytes in an encoded block.
     *
     * @see https://en.wikipedia.org/wiki/Consistent_Overhead_Byte_Stuffing
    """
    @staticmethod
    @typing.overload
    def decode_packet(encoded_data: typing_extensions.Buffer) -> list[int]:
        """
        *
           * @brief Decode a single packet from COBS-encoded data
           *
           * @param encoded_data COBS-encoded data
           * @return Decoded packet data, or empty if invalid
        """
    @staticmethod
    @typing.overload
    def decode_packet(encoded_data: typing_extensions.Buffer, output: typing_extensions.Buffer) -> int:
        """
        *
           * @brief Decode a single packet to existing buffer
           *
           * @param encoded_data COBS-encoded data
           * @param output Output buffer span (must be at least max_decoded_size)
           * @return Number of bytes written to output, or 0 if decoding failed
        """
    @staticmethod
    @typing.overload
    def encode_packet(data: typing_extensions.Buffer) -> list[int]:
        """
        *
           * @brief Encode a single packet
           *
           * @param data Input data to encode
           * @return Encoded data with COBS encoding and delimiter
        """
    @staticmethod
    @typing.overload
    def encode_packet(data: typing_extensions.Buffer, output: typing_extensions.Buffer) -> int:
        """
        *
           * @brief Encode a single packet to existing buffer
           *
           * @param data Input data to encode
           * @param output Output buffer span (must be at least max_encoded_size)
           * @return Number of bytes written to output
        """
    @staticmethod
    def max_decoded_size(encoded_len: typing.SupportsInt | typing.SupportsIndex) -> int:
        """
        *
           * @brief Calculate maximum decoded size for a given encoded length
           *
           * @param encoded_len Length of COBS-encoded data
           * @return Maximum number of bytes needed for decoding (accounts for delimiter)
        """
    @staticmethod
    def max_encoded_size(payload_len: typing.SupportsInt | typing.SupportsIndex) -> int:
        """
        *
           * @brief Calculate maximum encoded size for a given payload length
           *
           * @param payload_len Length of input data
           * @return Maximum number of bytes needed for encoding (including delimiter)
        """
    def __init__(self) -> None:
        ...
class CobsStreamDecoder:
    """
    *
     * @brief Streaming decoder for multiple COBS-encoded packets
     *
     * Useful for processing incoming data streams where packets may arrive
     * in fragments or multiple packets may arrive together.
    """
    def __init__(self) -> None:
        ...
    @typing.overload
    def add_data(self, data: typing_extensions.Buffer) -> None:
        """
        *
           * @brief Add encoded data to the decoder buffer
           *
           * @param data New encoded data span
        """
    @typing.overload
    def add_data(self, data: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex]) -> None:
        """
        *
           * @brief Add encoded data to the decoder buffer (move semantics)
           *
           * @param data New encoded data vector (will be moved)
        """
    def buffer_size(self) -> int:
        """
        *
           * @brief Get the size of buffered data
           *
           * @return Number of bytes currently buffered
        """
    def clear(self) -> None:
        """
        *
           * @brief Clear all buffered data
        """
    def extract_packet(self) -> list[int] | None:
        """
        *
           * @brief Try to extract the next complete packet. Removes the extracted data from the buffer.
           *
           * @return Decoded packet data, or empty if no complete packet found
        """
    def remaining_data(self) -> list[int]:
        """
        *
           * @brief Access remaining unprocessed data for debug purposes
           *
           * @return Const reference to buffered data that hasn't been processed yet
        """
class CobsStreamEncoder:
    """
    *
     * @brief Streaming encoder for multiple packets
     *
     * Useful for batching multiple packets together for transmission
     * or for building up data to send in chunks.
    """
    def __init__(self) -> None:
        ...
    @typing.overload
    def add_packet(self, data: typing_extensions.Buffer) -> None:
        """
        *
           * @brief Add a packet to be encoded
           *
           * @param data Packet data span
        """
    @typing.overload
    def add_packet(self, data: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex]) -> None:
        """
        *
           * @brief Add a packet to be encoded (move semantics)
           *
           * @param data Packet data vector (will be moved)
        """
    def buffer_size(self) -> int:
        """
        *
           * @brief Get the current buffer size
           *
           * @return Number of bytes currently buffered
        """
    def clear(self) -> None:
        """
        *
           * @brief Clear all buffered data
        """
    @typing.overload
    def extract_data(self, max_size: typing.SupportsInt | typing.SupportsIndex) -> list[int]:
        """
        *
           * @brief Extract encoded data up to a maximum size
           *
           * @param max_size Maximum number of bytes to extract
           * @return Encoded data up to max_size bytes
        """
    @typing.overload
    def extract_data(self, output: typing.SupportsInt | typing.SupportsIndex, max_size: typing.SupportsInt | typing.SupportsIndex) -> int:
        """
        *
           * @brief Extract encoded data directly to a buffer
           *
           * @param output Output buffer to write data to
           * @param max_size Maximum number of bytes to extract
           * @return Number of bytes actually written to output
        """
    def get_encoded_data(self) -> list[int]:
        """
        *
           * @brief Get all encoded data as a single buffer for debug purposes
           *
           * @return All encoded packets concatenated, const reference
        """
class Rgb:
    """
    *
     * @brief Class representing a color using RGB color space.
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    def __add__(self, rhs: Rgb) -> Rgb:
        """
        *
           * @brief Perform additive color blending (averaging)
           * @param rhs Other color to add to this color to create the resultant color
           * @return Resultant color from blending this color with the \\p rhs color.
        """
    def __eq__(self, rhs: Rgb) -> bool:  # type: ignore[override]
        ...
    def __iadd__(self, rhs: Rgb) -> Rgb:
        """
        *
           * @brief Perform additive color blending (averaging)
           * @param rhs Other color to add to this color
        """
    @typing.overload
    def __init__(self) -> None:
        ...
    @typing.overload
    def __init__(self, r: typing.SupportsFloat | typing.SupportsIndex, g: typing.SupportsFloat | typing.SupportsIndex, b: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Construct an Rgb object from the provided rgb values.
           * @note If provided values outside the range [0,1], it will rescale them to
           *       be within the range [0,1] by dividing by 255.
           * @param r Floating point value for the red channel, should be in range [0,
           *        1]
           * @param g Floating point value for the green channel, should be in range
           *        [0, 1]
           * @param b Floating point value for the blue channel, should be in range
           *        [0, 1]
        """
    @typing.overload
    def __init__(self, rgb: Rgb) -> None:
        """
        *
           * @brief Copy-construct an Rgb object from the provided object.
           * @note If provided values outside the range [0,1], it will rescale them to
           *       be within the range [0,1] by dividing by 255.
           * @param rgb Rgb struct containing the values to copy.
        """
    @typing.overload
    def __init__(self, hsv: Hsv) -> None:
        """
        *
           * @brief Construct an Rgb object from the provided Hsv object.
           * @note This calls hsv.rgb() on the provided object, which means that invalid
           *       HSV data (not in the ranges [0,360], [0,1], and [0,1]) could lead to
           *       bad RGB data. The Rgb constructor will automatically convert the
           *       values to be in the proper range, but the perceived color will be
           *       changed.
           * @param hsv Hsv object to copy.
        """
    @typing.overload
    def __init__(self, hex: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        *
           * @brief Construct an Rgb object from the provided hex value.
           * @param hex Hex value to convert to RGB. The hex value should be in the
           *        format 0xRRGGBB.
        """
    def __ne__(self, rhs: Rgb) -> bool:  # type: ignore[override]
        ...
    def hex(self) -> int:
        """
        *
           * @brief Get the hex representation of this RGB color.
           * @return The hex representation of this RGB color.
        """
    def hsv(self) -> Hsv:
        """
        *
           * @brief Get a HSV representation of this RGB color.
           * @return An HSV object containing the HSV representation.
        """
    @property
    def b(self) -> float:
        """
        /< Blue value in [0, 1]
        """
    @b.setter
    def b(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def g(self) -> float:
        """
        /< Green value in [0, 1]
        """
    @g.setter
    def g(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def r(self) -> float:
        """
        /< Red value in [0, 1]
        """
    @r.setter
    def r(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class Hsv:
    """
    *
     * @brief Class representing a color using HSV color space.
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    def __eq__(self, rhs: Hsv) -> bool:  # type: ignore[override]
        ...
    @typing.overload
    def __init__(self) -> None:
        ...
    @typing.overload
    def __init__(self, h: typing.SupportsFloat | typing.SupportsIndex, s: typing.SupportsFloat | typing.SupportsIndex, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Construct a Hsv object from the provided values.
           * @param h Hue - will be clamped to be in range [0, 360]
           * @param s Saturation - will be clamped to be in range [0, 1]
           * @param v Value - will be clamped to be in range [0, 1]
        """
    @typing.overload
    def __init__(self, hsv: Hsv) -> None:
        """
        *
           * @brief Copy-construct the Hsv object
           * @param hsv Object to copy from.
        """
    @typing.overload
    def __init__(self, rgb: Rgb) -> None:
        """
        *
           * @brief Construct Hsv object from Rgb object. Calls rgb.hsv() to perform
           *        the conversion.
           * @param rgb The Rgb object to convert and copy.
        """
    def __ne__(self, rhs: Hsv) -> bool:  # type: ignore[override]
        ...
    def rgb(self) -> Rgb:
        """
        *
           * @brief Get a RGB representation of this HSV color.
           * @return An RGB object containing the RGB representation.
        """
    @property
    def h(self) -> float:
        """
        /< Hue in [0, 360]
        """
    @h.setter
    def h(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def s(self) -> float:
        """
        /< Saturation in [0, 1]
        """
    @s.setter
    def s(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def v(self) -> float:
        """
        /< Value in [0, 1]
        """
    @v.setter
    def v(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class FtpServer:
    """
    / \\brief A class that implements a FTP server.
    """
    def __init__(self, ip_address: str, port: typing.SupportsInt | typing.SupportsIndex, root: os.PathLike | str | bytes) -> None:
        """
        / \\brief A class that implements a FTP server.
        / 
        ote The IP Address is not currently used to select the right
        /       interface, but is instead passed to the FtpClientSession so that
        /       it can be used in the PASV command.
        / \\param ip_address The IP address to listen on.
        / \\param port The port to listen on.
        / \\param root The root directory of the FTP server.
        """
    def start(self) -> bool:
        """
        / \\brief Start the FTP server.
        / Bind to the port and start accepting connections.
        / \\return True if the server was started, False otherwise.
        """
    def stop(self) -> None:
        """
        / \\brief Stop the FTP server.
        """
class Battery:
    """
    / @brief State of charge (SoC) of a rechargeable battery pack, estimated from
    /        its voltage and, where the board measures it, its current.
    /
    / @details A pack's voltage only tells its state of charge at rest. Charging
    / lifts it (the charge current through the pack's resistance, plus
    / polarization that takes minutes to relax), and a load pulls it down. A
    / charger in its constant-voltage stage holds it at the full voltage whatever
    / the charge. So a voltage-only estimate reads 95-100 % for a pack that is
    / much emptier as soon as it starts charging. This class instead combines:
    /
    / - **The rest voltage.** The cell's rest (open-circuit) voltage curve at the
    /   measured voltage, corrected by the current through the pack's resistance
    /   (I x R). The resistance is learned from the voltage step of every
    /   current step (a charger switching on or off). At rest (the charger off
    /   and no current for Config::rest_time) the estimate is this value.
    / - **Counting.** While current flows, the charge in or out (current x time /
    /   capacity) moves the estimate. Meanwhile it is pulled slowly
    /   (Config::voltage_correction_time) toward the rest-voltage estimate, so a
    /   poor starting point heals instead of persisting. The rest-voltage estimate
    /   also bounds it: from above while charging (the voltage still reads high
    /   by the polarization), from below while discharging.
    / - **The end of a charge.** 100 % once the charger reports it is done
    /   (Reading::charge_complete), or once the current has tapered below
    /   Config::full_current_ma at the full voltage. It holds 100 % until a rest
    /   reading falls below Config::full_hold_percent, so a full pack does not drop
    /   to its relaxed ~95 % the moment charging stops, or until the pack has
    /   given up 1 % of its capacity: a device that runs on it never rests, so
    /   counting takes over from there. Neither ends a charge while the pack
    /   discharges.
    / - **Voltage only** (Reading::current_measured False): the rest curve, or
    /   Config::charge_curve while the charger is on.
    /
    / Call update() with each reading of the battery, every second or few. The
    / class holds no hardware. Each chemistry preset (BatteryLipo, BatteryLion)
    / supplies its cell curve, and any Config may be customized with other curves
    / (espp::piecewise_linear points: cell volts -> SoC in [0, 1]).
    /
    / \\section battery_ex1 Battery Example
    / \\snippet battery_example.cpp battery example
    """
    class Config:
        """
        / Configuration of the pack and of the estimate
        """
        def __init__(self, name: str = 'Battery', num_cells: typing.SupportsInt | typing.SupportsIndex = 1, capacity_mah: typing.SupportsFloat | typing.SupportsIndex = 1000.0, rest_curve: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]] = [], charge_curve: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]] = [], full_cell_voltage: typing.SupportsFloat | typing.SupportsIndex = 4.199999809265137, full_current_ma: typing.SupportsFloat | typing.SupportsIndex = 0.0, full_hold_percent: typing.SupportsFloat | typing.SupportsIndex = 95.0, internal_resistance_ohm: typing.SupportsFloat | typing.SupportsIndex = 0.10000000149011612, resistance_learn_rate: typing.SupportsFloat | typing.SupportsIndex = 0.25, charge_efficiency: typing.SupportsFloat | typing.SupportsIndex = 0.9900000095367432, voltage_correction_time: datetime.timedelta = ..., rest_time: datetime.timedelta = ..., rest_current_ma: typing.SupportsFloat | typing.SupportsIndex = 5.0, max_count_gap: datetime.timedelta = ..., log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def capacity_mah(self) -> float:
            """
            /< The pack's capacity
            """
        @capacity_mah.setter
        def capacity_mah(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def charge_curve(self) -> list[tuple[float, float]]:
            """
            /< Optional, per cell: voltage while charging -> SoC, used only when the current is not measured
            """
        @charge_curve.setter
        def charge_curve(self, arg0: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]]) -> None:
            ...
        @property
        def charge_efficiency(self) -> float:
            """
            /< Fraction of the charge in that the pack keeps
            """
        @charge_efficiency.setter
        def charge_efficiency(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def full_cell_voltage(self) -> float:
            """
            /< The charger's constant-voltage level, per cell
            """
        @full_cell_voltage.setter
        def full_cell_voltage(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def full_current_ma(self) -> float:
            """
            /< The charge is complete once the current tapers below this at the full voltage (0: capacity / 20)
            """
        @full_current_ma.setter
        def full_current_ma(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def full_hold_percent(self) -> float:
            """
            /< After a completed charge, 100 % until a rest reading falls below this (or the pack has discharged 1 % of its capacity)
            """
        @full_hold_percent.setter
        def full_hold_percent(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def internal_resistance_ohm(self) -> float:
            """
            /< The pack's (cells, protection, wiring), for the I x R correction, until a current step measures it
            """
        @internal_resistance_ohm.setter
        def internal_resistance_ohm(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Log verbosity
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def max_count_gap(self) -> datetime.timedelta:
            """
            /< Longer gaps between readings count nothing
            """
        @max_count_gap.setter
        def max_count_gap(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def name(self) -> str:
            """
            /< Name, for the logger's tag
            """
        @name.setter
        def name(self, arg0: str) -> None:
            ...
        @property
        def num_cells(self) -> int:
            """
            /< Cells in series
            """
        @num_cells.setter
        def num_cells(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def resistance_learn_rate(self) -> float:
            """
            /< How far each measured step moves the resistance (0: keep internal_resistance_ohm)
            """
        @resistance_learn_rate.setter
        def resistance_learn_rate(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def rest_current_ma(self) -> float:
            """
            /< Below this (either way) no current is flowing
            """
        @rest_current_ma.setter
        def rest_current_ma(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def rest_curve(self) -> list[tuple[float, float]]:
            """
            /< Per cell: rest (open-circuit) voltage -> SoC
            """
        @rest_curve.setter
        def rest_curve(self, arg0: collections.abc.Sequence[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]]) -> None:
            ...
        @property
        def rest_time(self) -> datetime.timedelta:
            """
            /< Charger off and no current this long: at rest
            """
        @rest_time.setter
        def rest_time(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def voltage_correction_time(self) -> datetime.timedelta:
            """
            /< Time constant of the pull toward the rest-voltage estimate while current flows (0: none)
            """
        @voltage_correction_time.setter
        def voltage_correction_time(self, arg0: datetime.timedelta) -> None:
            ...
    class Reading:
        """
        / One reading of the pack
        """
        def __init__(self, voltage_v: typing.SupportsFloat | typing.SupportsIndex = 0.0, charge_current_ma: typing.SupportsFloat | typing.SupportsIndex = 0.0, charger_on: bool = False, charge_complete: bool = False, current_measured: bool = True) -> None:
            ...
        @property
        def charge_complete(self) -> bool:
            """
            /< The charger reports the charge done (its status pin; not while the pack discharges)
            """
        @charge_complete.setter
        def charge_complete(self, arg0: bool) -> None:
            ...
        @property
        def charge_current_ma(self) -> float:
            """
            /< Current into the pack: positive while charging, negative while discharging (if the board sees it)
            """
        @charge_current_ma.setter
        def charge_current_ma(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def charger_on(self) -> bool:
            """
            /< Whether the charger is charging (or may be: enabled, not paused, and its status, if known, says charging)
            """
        @charger_on.setter
        def charger_on(self, arg0: bool) -> None:
            ...
        @property
        def current_measured(self) -> bool:
            """
            /< False: charge_current_ma is not known (voltage only)
            """
        @current_measured.setter
        def current_measured(self, arg0: bool) -> None:
            ...
        @property
        def voltage_v(self) -> float:
            """
            /< The pack's voltage
            """
        @voltage_v.setter
        def voltage_v(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class State:
        """
        / The estimate after a reading
        """
        def __init__(self, soc_percent: typing.SupportsFloat | typing.SupportsIndex = 0.0, voltage_soc_percent: typing.SupportsFloat | typing.SupportsIndex = 0.0, resistance_ohm: typing.SupportsFloat | typing.SupportsIndex = 0.0, counted_mah: typing.SupportsFloat | typing.SupportsIndex = 0.0, charging: bool = False, full: bool = False, at_rest: bool = False) -> None:
            ...
        @property
        def at_rest(self) -> bool:
            """
            /< The last reading was a rest reading
            """
        @at_rest.setter
        def at_rest(self, arg0: bool) -> None:
            ...
        @property
        def charging(self) -> bool:
            """
            /< Charge current is flowing (or, not measured, the charger is on)
            """
        @charging.setter
        def charging(self, arg0: bool) -> None:
            ...
        @property
        def counted_mah(self) -> float:
            """
            /< Charge counted since the last rest reading (in: +)
            """
        @counted_mah.setter
        def counted_mah(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def full(self) -> bool:
            """
            /< A charge completed (and holds: full_hold_percent)
            """
        @full.setter
        def full(self, arg0: bool) -> None:
            ...
        @property
        def resistance_ohm(self) -> float:
            """
            /< The pack's resistance in use (learned)
            """
        @resistance_ohm.setter
        def resistance_ohm(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def soc_percent(self) -> float:
            """
            /< The estimate, 0 - 100
            """
        @soc_percent.setter
        def soc_percent(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def voltage_soc_percent(self) -> float:
            """
            /< The rest curve alone at the I x R corrected voltage
            """
        @voltage_soc_percent.setter
        def voltage_soc_percent(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __init__(self, arg0: Battery.Config) -> None:
        ...
    def config(self) -> Battery.Config:
        """
        / @brief The configuration in use (full_current_ma filled in)
        / @return The configuration
        """
    def reset(self) -> None:
        """
        / @brief Forget the pack: the next reading starts a new estimate (call it
        /        when the pack is removed or replaced). The learned resistance goes
        /        back to Config::internal_resistance_ohm.
        """
    def soc_from_rest_voltage(self, pack_voltage_v: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        / @brief The SoC the rest curve gives for a pack voltage
        / @param pack_voltage_v The pack's rest (open-circuit) voltage
        / @return SoC in percent, 0 - 100
        """
    def state(self) -> Battery.State:
        """
        / @brief The estimate after the last update()
        / @return The estimate
        """
    @typing.overload
    def update(self, reading: Battery.Reading) -> Battery.State:
        """
        / @brief Update the estimate with a reading taken now
        / @param reading The pack's voltage, current and charger state
        / @return The estimate
        """
    @typing.overload
    def update(self, reading: Battery.Reading, now: datetime.timedelta) -> Battery.State:
        """
        / @brief Update the estimate with a reading taken at a given time
        / @param reading The pack's voltage, current and charger state
        / @param now When the reading was taken (steady clock)
        / @return The estimate
        """
class BatteryLipo(Battery):
    """
    / @brief A lithium polymer (LiPo, pouch cell) pack: 3.7 V nominal, 4.2 V full
    /        per cell.
    /
    / @details Battery with a LiPo cell's typical rest-voltage curve. Real cells
    / differ, and so do the same cells with age and temperature. For a better
    / estimate, measure your cell's curve and construct an espp::Battery with it,
    / starting from BatteryLipo::default_config().
    /
    / \\section battery_lipo_ex1 Battery Example
    / \\snippet battery_example.cpp battery example
    """
    class Config:
        """
        / The common settings of a LiPo pack (the rest of Battery::Config keeps its
        / defaults)
        """
        def __init__(self, num_cells: typing.SupportsInt | typing.SupportsIndex = 1, capacity_mah: typing.SupportsFloat | typing.SupportsIndex = 1000.0, internal_resistance_ohm: typing.SupportsFloat | typing.SupportsIndex = 0.10000000149011612, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def capacity_mah(self) -> float:
            """
            /< The pack's capacity
            """
        @capacity_mah.setter
        def capacity_mah(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def internal_resistance_ohm(self) -> float:
            """
            /< The pack's (cells, protection, wiring), until a current step measures it
            """
        @internal_resistance_ohm.setter
        def internal_resistance_ohm(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Log verbosity
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def num_cells(self) -> int:
            """
            /< Cells in series
            """
        @num_cells.setter
        def num_cells(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    rest_curve: typing.ClassVar[list] = [(3.2699999809265137, 0.0), (3.609999895095825, 0.05000000074505806), (3.690000057220459, 0.10000000149011612), (3.7100000381469727, 0.15000000596046448), (3.7300000190734863, 0.20000000298023224), (3.75, 0.25), (3.7699999809265137, 0.30000001192092896), (3.7899999618530273, 0.3499999940395355), (3.799999952316284, 0.4000000059604645), (3.819999933242798, 0.44999998807907104), (3.8399999141693115, 0.5), (3.8499999046325684, 0.550000011920929), (3.869999885559082, 0.6000000238418579), (3.9100000858306885, 0.6499999761581421), (3.950000047683716, 0.699999988079071), (3.9800000190734863, 0.75), (4.019999980926514, 0.800000011920929), (4.079999923706055, 0.8500000238418579), (4.110000133514404, 0.8999999761581421), (4.150000095367432, 0.949999988079071), (4.199999809265137, 1.0)]
    """
    / A LiPo cell's typical rest (open-circuit) voltage -> SoC
    """
    @staticmethod
    def default_config(config: BatteryLipo.Config) -> Battery.Config:
        """
        / @brief A Battery::Config for a LiPo pack, to customize further
        / @param config The common settings
        / @return The full configuration, with the LiPo curve and full voltage
        """
    def __init__(self, arg0: BatteryLipo.Config) -> None:
        ...
class BatteryLion(Battery):
    """
    / @brief A lithium-ion (Li-ion, cylindrical NMC cell: 18650, 21700, camera
    /        packs such as the NP-F series) pack: 3.6-3.7 V nominal, 4.2 V full
    /        per cell.
    /
    / @details Battery with a typical NMC cell's rest-voltage curve. It sits lower
    / than a LiPo's through the middle of the charge (3.80 V is ~50 % here, ~40 %
    / on BatteryLipo's). Real cells differ, and so do the same cells with age and
    / temperature. For a better estimate, measure your cell's curve and construct
    / an espp::Battery with it, starting from BatteryLion::default_config().
    /
    / \\section battery_lion_ex1 Battery Example
    / \\snippet battery_example.cpp battery example
    """
    class Config:
        """
        / The common settings of a Li-ion pack (the rest of Battery::Config keeps
        / its defaults)
        """
        def __init__(self, num_cells: typing.SupportsInt | typing.SupportsIndex = 1, capacity_mah: typing.SupportsFloat | typing.SupportsIndex = 2000.0, internal_resistance_ohm: typing.SupportsFloat | typing.SupportsIndex = 0.10000000149011612, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def capacity_mah(self) -> float:
            """
            /< The pack's capacity
            """
        @capacity_mah.setter
        def capacity_mah(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def internal_resistance_ohm(self) -> float:
            """
            /< The pack's (cells, protection, wiring), until a current step measures it
            """
        @internal_resistance_ohm.setter
        def internal_resistance_ohm(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Log verbosity
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def num_cells(self) -> int:
            """
            /< Cells in series
            """
        @num_cells.setter
        def num_cells(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    rest_curve: typing.ClassVar[list] = [(3.0, 0.0), (3.299999952316284, 0.019999999552965164), (3.450000047683716, 0.05000000074505806), (3.5299999713897705, 0.10000000149011612), (3.619999885559082, 0.20000000298023224), (3.680000066757202, 0.30000001192092896), (3.740000009536743, 0.4000000059604645), (3.799999952316284, 0.5), (3.869999885559082, 0.6000000238418579), (3.940000057220459, 0.699999988079071), (4.019999980926514, 0.800000011920929), (4.099999904632568, 0.8999999761581421), (4.190000057220459, 1.0)]
    """
    / A Li-ion (NMC) cell's typical rest (open-circuit) voltage -> SoC
    """
    @staticmethod
    def default_config(config: BatteryLion.Config) -> Battery.Config:
        """
        / @brief A Battery::Config for a Li-ion pack, to customize further
        / @param config The common settings
        / @return The full configuration, with the Li-ion curve and full voltage
        """
    def __init__(self, arg0: BatteryLion.Config) -> None:
        ...
class Vector2d_int:
    """
    *
     * @brief Container representing a 2 dimensional vector.
     *
     * Provides getters/setters, an index operator, and vector / scalar math
     * utilities (dot and cross products, normalization, angles, rotation). Its
     * floating point math runs in the vector's own type: a Vector2d<double>
     * computes in double.
     *
     * \\section vector_ex1 Example
     * \\snippet math_example.cpp vector2d example
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    @staticmethod
    def unit_x() -> Vector2d_int:
        """
        / @brief The unit vector along X.
        """
    @staticmethod
    def unit_y() -> Vector2d_int:
        """
        / @brief The unit vector along Y.
        """
    @staticmethod
    def zero() -> Vector2d_int:
        """
        / @brief The vector (0, 0).
        """
    def __add__(self, rhs: Vector2d_int) -> Vector2d_int:
        """
        *
           * @brief Return a new vector, which is the addition of this vector and the
           *        provided vector.
           * @param rhs The vector to add to this vector.
           * @return Resultant vector addition.
        """
    def __eq__(self, other: Vector2d_int) -> bool:  # type: ignore[override]
        """
        *
           * @brief Spaceship operator for comparing two vectors.
           * @param other The vector to compare against.
           * @return -1 if this vector is less than \\p other, 0 if they are equal, 1 if
           *         this vector is greater than \\p other (by x, then by y).
        """
    def __ge__(self, other: Vector2d_int) -> bool:
        """
        *
           * @brief Spaceship operator for comparing two vectors.
           * @param other The vector to compare against.
           * @return -1 if this vector is less than \\p other, 0 if they are equal, 1 if
           *         this vector is greater than \\p other (by x, then by y).
        """
    def __getitem__(self, index: typing.SupportsInt | typing.SupportsIndex) -> int:
        """
        The element at index (0 = x, 1 = y; -1 = y).
        """
    def __gt__(self, other: Vector2d_int) -> bool:
        """
        *
           * @brief Spaceship operator for comparing two vectors.
           * @param other The vector to compare against.
           * @return -1 if this vector is less than \\p other, 0 if they are equal, 1 if
           *         this vector is greater than \\p other (by x, then by y).
        """
    def __iadd__(self, rhs: Vector2d_int) -> Vector2d_int:
        """
        *
           * @brief Return the vector added with the provided vector.
           * @param rhs The vector to add to this vector.
           * @return Resultant vector addition.
        """
    def __imul__(self, v: typing.SupportsInt | typing.SupportsIndex) -> Vector2d_int:
        """
        *
           * @brief Return the vector multiplied by the provided value.
           * @param v Value the vector should be scaled by.
           * @return Resultant scaled vector.
        """
    @typing.overload
    def __init__(self) -> None:
        """
        *
           * @brief Constructor for the vector (0, 0). Unlike the one from values, not
           *        explicit, so {} and a Config that leaves a Vector2d out compile.
        """
    @typing.overload
    def __init__(self, x: typing.SupportsInt | typing.SupportsIndex, y: typing.SupportsInt | typing.SupportsIndex = 0) -> None:
        """
        *
           * @brief Constructor for the vector.
           * @param x The starting X value.
           * @param y The starting Y value.
        """
    @typing.overload
    def __init__(self, values: typing.Annotated[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], "FixedSize(2)"]) -> None:
        """
        *
           * @brief Constructor from an array of two values.
           * @param values The X and Y values, in that order.
        """
    @typing.overload
    def __init__(self, other: Vector2d_int) -> None:
        """
        *
           * @brief Vector copy constructor.
           * @param other Vector to copy.
        """
    def __isub__(self, rhs: Vector2d_int) -> Vector2d_int:
        """
        *
           * @brief Return the provided vector subtracted from this vector.
           * @param rhs The vector to subtract from this vector.
           * @return Resultant vector subtraction.
        """
    @typing.overload
    def __itruediv__(self, v: typing.SupportsInt | typing.SupportsIndex) -> Vector2d_int:
        """
        *
           * @brief Return the vector divided by the provided value.
           * @param v Value the vector should be divided by. Dividing by 0 leaves the
           *          vector unchanged.
           * @return Resultant scaled vector.
        """
    @typing.overload
    def __itruediv__(self, v: Vector2d_int) -> Vector2d_int:
        """
        *
           * @brief Return the vector divided by the provided vector values.
           * @param v Vector of values the vector should be divided by. An element of
           *          0 leaves that element unchanged.
           * @return Resultant scaled vector.
        """
    def __le__(self, other: Vector2d_int) -> bool:
        """
        *
           * @brief Spaceship operator for comparing two vectors.
           * @param other The vector to compare against.
           * @return -1 if this vector is less than \\p other, 0 if they are equal, 1 if
           *         this vector is greater than \\p other (by x, then by y).
        """
    def __len__(self) -> int:
        """
        2: x and y.
        """
    def __lt__(self, other: Vector2d_int) -> bool:
        """
        *
           * @brief Spaceship operator for comparing two vectors.
           * @param other The vector to compare against.
           * @return -1 if this vector is less than \\p other, 0 if they are equal, 1 if
           *         this vector is greater than \\p other (by x, then by y).
        """
    def __mul__(self, v: typing.SupportsInt | typing.SupportsIndex) -> Vector2d_int:
        """
        *
           * @brief Return a scaled version of the vector, multiplied by the provided
           *        value.
           * @param v Value the vector should be multiplied by.
           * @return Resultant scaled vector.
        """
    def __neg__(self) -> Vector2d_int:
        """
        *
           * @brief Negate the vector.
           * @return The new vector which is the negative.
        """
    def __setitem__(self, index: typing.SupportsInt | typing.SupportsIndex, value: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        Set the element at index.
        """
    def __sub__(self, rhs: Vector2d_int) -> Vector2d_int:
        """
        *
           * @brief Return a new vector which is the provided vector subtracted from
           *        this vector.
           * @param rhs The vector to subtract from this vector.
           * @return Resultant vector subtraction.
        """
    @typing.overload
    def __truediv__(self, v: typing.SupportsInt | typing.SupportsIndex) -> Vector2d_int:
        """
        *
           * @brief Return a scaled version of the vector, divided by the provided
           *        value.
           * @param v Value the vector should be divided by. Dividing by 0 returns the
           *          vector unchanged.
           * @return Resultant scaled vector.
        """
    @typing.overload
    def __truediv__(self, v: Vector2d_int) -> Vector2d_int:
        """
        *
           * @brief Return a scaled version of the vector, divided by the provided
           *        vector value. Scales x and y independently.
           * @param v Vector values the vector should be divided by. An element of 0
           *          leaves that element unchanged.
           * @return Resultant scaled vector.
        """
    def cross(self, other: Vector2d_int) -> int:
        """
        *
           * @brief The 2D cross product: the z part of the 3D cross product of the
           *        two vectors with z = 0.
           * @param other The second vector.
           * @return x1*y2 - y1*x2: > 0 when \\p other is counter-clockwise from this
           *         vector, 0 when they are parallel.
        """
    def distance(self, other: Vector2d_int) -> int:
        """
        *
           * @brief Distance from this point to another.
           * @param other The other point.
           * @return ||this - other||, truncated for an integer vector (see magnitude()).
        """
    def dot(self, other: Vector2d_int) -> int:
        """
        *
           * @brief Dot product of this vector with another vector.
           * @param other The second vector
           * @return The dot product (x1*x2 + y1*y2)
        """
    def is_near(self, other: Vector2d_int, tolerance: typing.SupportsInt | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Whether this vector is within a tolerance of another, per element.
           * @param other The other vector.
           * @param tolerance The largest difference allowed in each element.
           * @return True if |this[i] - other[i]| <= tolerance for each i.
        """
    def magnitude(self) -> int:
        """
        *
           * @brief Returns vector magnitude: ||v||.
           * @return The magnitude. For a floating point vector, without overflow or
           *         underflow in between (std::hypot). For an integer vector, the
           *         square root truncated: Vector2i(1, 1).magnitude() is 1.
        """
    def magnitude_squared(self) -> int:
        """
        *
           * @brief Returns vector magnitude squared: ||v||^2.
           * @return The magnitude squared.
        """
    def normalize(self) -> Vector2d_int:
        """
        *
           * @brief Normalize this vector in place (the zero vector stays zero).
           * @return This vector.
        """
    def normalized(self) -> Vector2d_int:
        """
        *
           * @brief Return normalized (unit length) version of the vector.
           * @return The normalized vector, or the vector unchanged if it is zero. An
           *         integer vector is divided by its truncated magnitude.
        """
    def perpendicular(self) -> Vector2d_int:
        """
        *
           * @brief This vector turned a quarter turn counter-clockwise.
           * @return (-y, x).
        """
    def scaled(self, other: Vector2d_int) -> Vector2d_int:
        """
        *
           * @brief Element-wise (Hadamard) product.
           * @param other The other vector.
           * @return (x * other.x, y * other.y).
        """
    def to_array(self) -> typing.Annotated[list[int], "FixedSize(2)"]:
        """
        *
           * @brief The two values as an array.
           * @return {x, y}.
        """
    @typing.overload
    def x(self) -> int:
        """
        *
           * @brief Getter for the x value.
           * @return The current x value.
        """
    @typing.overload
    def x(self, v: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        *
           * @brief Setter for the x value.
           * @param v New value for \\c x.
        """
    @typing.overload
    def y(self) -> int:
        """
        *
           * @brief Getter for the y value.
           * @return The current y value.
        """
    @typing.overload
    def y(self, v: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        *
           * @brief Setter for the y value.
           * @param v New value for \\c y.
        """
class Vector2d_float:
    """
    *
     * @brief Container representing a 2 dimensional vector.
     *
     * Provides getters/setters, an index operator, and vector / scalar math
     * utilities (dot and cross products, normalization, angles, rotation). Its
     * floating point math runs in the vector's own type: a Vector2d<double>
     * computes in double.
     *
     * \\section vector_ex1 Example
     * \\snippet math_example.cpp vector2d example
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    @staticmethod
    def unit_x() -> Vector2d_float:
        """
        / @brief The unit vector along X.
        """
    @staticmethod
    def unit_y() -> Vector2d_float:
        """
        / @brief The unit vector along Y.
        """
    @staticmethod
    def zero() -> Vector2d_float:
        """
        / @brief The vector (0, 0).
        """
    def __add__(self, rhs: Vector2d_float) -> Vector2d_float:
        """
        *
           * @brief Return a new vector, which is the addition of this vector and the
           *        provided vector.
           * @param rhs The vector to add to this vector.
           * @return Resultant vector addition.
        """
    def __eq__(self, other: Vector2d_float) -> bool:  # type: ignore[override]
        """
        *
           * @brief Spaceship operator for comparing two vectors.
           * @param other The vector to compare against.
           * @return -1 if this vector is less than \\p other, 0 if they are equal, 1 if
           *         this vector is greater than \\p other (by x, then by y).
        """
    def __ge__(self, other: Vector2d_float) -> bool:
        """
        *
           * @brief Spaceship operator for comparing two vectors.
           * @param other The vector to compare against.
           * @return -1 if this vector is less than \\p other, 0 if they are equal, 1 if
           *         this vector is greater than \\p other (by x, then by y).
        """
    def __getitem__(self, index: typing.SupportsInt | typing.SupportsIndex) -> float:
        """
        The element at index (0 = x, 1 = y; -1 = y).
        """
    def __gt__(self, other: Vector2d_float) -> bool:
        """
        *
           * @brief Spaceship operator for comparing two vectors.
           * @param other The vector to compare against.
           * @return -1 if this vector is less than \\p other, 0 if they are equal, 1 if
           *         this vector is greater than \\p other (by x, then by y).
        """
    def __iadd__(self, rhs: Vector2d_float) -> Vector2d_float:
        """
        *
           * @brief Return the vector added with the provided vector.
           * @param rhs The vector to add to this vector.
           * @return Resultant vector addition.
        """
    def __imul__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector2d_float:
        """
        *
           * @brief Return the vector multiplied by the provided value.
           * @param v Value the vector should be scaled by.
           * @return Resultant scaled vector.
        """
    @typing.overload
    def __init__(self) -> None:
        """
        *
           * @brief Constructor for the vector (0, 0). Unlike the one from values, not
           *        explicit, so {} and a Config that leaves a Vector2d out compile.
        """
    @typing.overload
    def __init__(self, x: typing.SupportsFloat | typing.SupportsIndex, y: typing.SupportsFloat | typing.SupportsIndex = 0) -> None:
        """
        *
           * @brief Constructor for the vector.
           * @param x The starting X value.
           * @param y The starting Y value.
        """
    @typing.overload
    def __init__(self, values: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(2)"]) -> None:
        """
        *
           * @brief Constructor from an array of two values.
           * @param values The X and Y values, in that order.
        """
    @typing.overload
    def __init__(self, other: Vector2d_float) -> None:
        """
        *
           * @brief Vector copy constructor.
           * @param other Vector to copy.
        """
    def __isub__(self, rhs: Vector2d_float) -> Vector2d_float:
        """
        *
           * @brief Return the provided vector subtracted from this vector.
           * @param rhs The vector to subtract from this vector.
           * @return Resultant vector subtraction.
        """
    @typing.overload
    def __itruediv__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector2d_float:
        """
        *
           * @brief Return the vector divided by the provided value.
           * @param v Value the vector should be divided by. Dividing by 0 leaves the
           *          vector unchanged.
           * @return Resultant scaled vector.
        """
    @typing.overload
    def __itruediv__(self, v: Vector2d_float) -> Vector2d_float:
        """
        *
           * @brief Return the vector divided by the provided vector values.
           * @param v Vector of values the vector should be divided by. An element of
           *          0 leaves that element unchanged.
           * @return Resultant scaled vector.
        """
    def __le__(self, other: Vector2d_float) -> bool:
        """
        *
           * @brief Spaceship operator for comparing two vectors.
           * @param other The vector to compare against.
           * @return -1 if this vector is less than \\p other, 0 if they are equal, 1 if
           *         this vector is greater than \\p other (by x, then by y).
        """
    def __len__(self) -> int:
        """
        2: x and y.
        """
    def __lt__(self, other: Vector2d_float) -> bool:
        """
        *
           * @brief Spaceship operator for comparing two vectors.
           * @param other The vector to compare against.
           * @return -1 if this vector is less than \\p other, 0 if they are equal, 1 if
           *         this vector is greater than \\p other (by x, then by y).
        """
    def __mul__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector2d_float:
        """
        *
           * @brief Return a scaled version of the vector, multiplied by the provided
           *        value.
           * @param v Value the vector should be multiplied by.
           * @return Resultant scaled vector.
        """
    def __neg__(self) -> Vector2d_float:
        """
        *
           * @brief Negate the vector.
           * @return The new vector which is the negative.
        """
    def __setitem__(self, index: typing.SupportsInt | typing.SupportsIndex, value: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        Set the element at index.
        """
    def __sub__(self, rhs: Vector2d_float) -> Vector2d_float:
        """
        *
           * @brief Return a new vector which is the provided vector subtracted from
           *        this vector.
           * @param rhs The vector to subtract from this vector.
           * @return Resultant vector subtraction.
        """
    @typing.overload
    def __truediv__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector2d_float:
        """
        *
           * @brief Return a scaled version of the vector, divided by the provided
           *        value.
           * @param v Value the vector should be divided by. Dividing by 0 returns the
           *          vector unchanged.
           * @return Resultant scaled vector.
        """
    @typing.overload
    def __truediv__(self, v: Vector2d_float) -> Vector2d_float:
        """
        *
           * @brief Return a scaled version of the vector, divided by the provided
           *        vector value. Scales x and y independently.
           * @param v Vector values the vector should be divided by. An element of 0
           *          leaves that element unchanged.
           * @return Resultant scaled vector.
        """
    def cross(self, other: Vector2d_float) -> float:
        """
        *
           * @brief The 2D cross product: the z part of the 3D cross product of the
           *        two vectors with z = 0.
           * @param other The second vector.
           * @return x1*y2 - y1*x2: > 0 when \\p other is counter-clockwise from this
           *         vector, 0 when they are parallel.
        """
    def distance(self, other: Vector2d_float) -> float:
        """
        *
           * @brief Distance from this point to another.
           * @param other The other point.
           * @return ||this - other||, truncated for an integer vector (see magnitude()).
        """
    def dot(self, other: Vector2d_float) -> float:
        """
        *
           * @brief Dot product of this vector with another vector.
           * @param other The second vector
           * @return The dot product (x1*x2 + y1*y2)
        """
    def is_near(self, other: Vector2d_float, tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Whether this vector is within a tolerance of another, per element.
           * @param other The other vector.
           * @param tolerance The largest difference allowed in each element.
           * @return True if |this[i] - other[i]| <= tolerance for each i.
        """
    def magnitude(self) -> float:
        """
        *
           * @brief Returns vector magnitude: ||v||.
           * @return The magnitude. For a floating point vector, without overflow or
           *         underflow in between (std::hypot). For an integer vector, the
           *         square root truncated: Vector2i(1, 1).magnitude() is 1.
        """
    def magnitude_squared(self) -> float:
        """
        *
           * @brief Returns vector magnitude squared: ||v||^2.
           * @return The magnitude squared.
        """
    def normalize(self) -> Vector2d_float:
        """
        *
           * @brief Normalize this vector in place (the zero vector stays zero).
           * @return This vector.
        """
    def normalized(self) -> Vector2d_float:
        """
        *
           * @brief Return normalized (unit length) version of the vector.
           * @return The normalized vector, or the vector unchanged if it is zero. An
           *         integer vector is divided by its truncated magnitude.
        """
    def perpendicular(self) -> Vector2d_float:
        """
        *
           * @brief This vector turned a quarter turn counter-clockwise.
           * @return (-y, x).
        """
    def scaled(self, other: Vector2d_float) -> Vector2d_float:
        """
        *
           * @brief Element-wise (Hadamard) product.
           * @param other The other vector.
           * @return (x * other.x, y * other.y).
        """
    def to_array(self) -> typing.Annotated[list[float], "FixedSize(2)"]:
        """
        *
           * @brief The two values as an array.
           * @return {x, y}.
        """
    @typing.overload
    def x(self) -> float:
        """
        *
           * @brief Getter for the x value.
           * @return The current x value.
        """
    @typing.overload
    def x(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Setter for the x value.
           * @param v New value for \\c x.
        """
    @typing.overload
    def y(self) -> float:
        """
        *
           * @brief Getter for the y value.
           * @return The current y value.
        """
    @typing.overload
    def y(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Setter for the y value.
           * @param v New value for \\c y.
        """
class Vector3d_float:
    """
    *
     * @brief Container representing a 3 dimensional vector.
     *
     * Provides getters/setters, an index operator, and vector / scalar math
     * utilities (dot and cross products, normalization, angles between vectors).
     *
     * Nothing here assumes a frame or a handedness: Quaternion (quaternion.hpp)
     * rotates these vectors in a right-handed frame, but a Vector3d is just three
     * numbers.
     *
     * \\section vector3d_ex1 Example
     * \\snippet math_example.cpp vector3d example
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    @staticmethod
    def unit_x() -> Vector3d_float:
        """
        / @brief The unit vector along X.
        """
    @staticmethod
    def unit_y() -> Vector3d_float:
        """
        / @brief The unit vector along Y.
        """
    @staticmethod
    def unit_z() -> Vector3d_float:
        """
        / @brief The unit vector along Z.
        """
    @staticmethod
    def zero() -> Vector3d_float:
        """
        / @brief The vector (0, 0, 0).
        """
    def __add__(self, rhs: Vector3d_float) -> Vector3d_float:
        """
        *
           * @brief Vector addition.
           * @param rhs The vector to add.
           * @return The sum.
        """
    def __copy__(self) -> Vector3d_float:
        ...
    def __deepcopy__(self, memo: dict) -> Vector3d_float:
        ...
    def __eq__(self, other: Vector3d_float) -> bool:  # type: ignore[override]
        """
        *
           * @brief Equality operator: every element equal.
           * @param other The vector to compare against.
           * @return True if each element of this vector equals the other's.
           * @note For floating point vectors, is_near() is usually what you want.
        """
    def __getitem__(self, index: typing.SupportsInt | typing.SupportsIndex) -> float:
        """
        The element at index (0 = x, 1 = y, 2 = z; -1 = z).
        """
    def __iadd__(self, rhs: Vector3d_float) -> Vector3d_float:
        """
        *
           * @brief Vector addition, in place.
           * @param rhs The vector to add.
           * @return This vector.
        """
    def __imul__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector3d_float:
        """
        *
           * @brief Scale by a scalar, in place.
           * @param v The scalar.
           * @return This vector.
        """
    @typing.overload
    def __init__(self, other: Vector3d_float) -> None:
        """
        A copy of another.
        """
    @typing.overload
    def __init__(self) -> None:
        """
        / @brief The vector (0, 0, 0). Not explicit, so a Vector3d member of a
        /        designated-initializer Config can be left out, or given as {}.
        """
    @typing.overload
    def __init__(self, x: typing.SupportsFloat | typing.SupportsIndex, y: typing.SupportsFloat | typing.SupportsIndex = 0, z: typing.SupportsFloat | typing.SupportsIndex = 0) -> None:
        """
        *
           * @brief Constructor from the three values.
           * @param x The starting X value.
           * @param y The starting Y value.
           * @param z The starting Z value.
        """
    @typing.overload
    def __init__(self, values: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(3)"]) -> None:
        """
        *
           * @brief Constructor from an array of three values.
           * @param values The X, Y and Z values, in that order.
        """
    def __isub__(self, rhs: Vector3d_float) -> Vector3d_float:
        """
        *
           * @brief Vector subtraction, in place.
           * @param rhs The vector to subtract.
           * @return This vector.
        """
    def __itruediv__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector3d_float:
        """
        *
           * @brief Divide by a scalar, in place.
           * @param v The scalar. Dividing by 0 leaves the vector unchanged.
           * @return This vector.
        """
    def __len__(self) -> int:
        """
        3: x, y and z.
        """
    def __mul__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector3d_float:
        """
        *
           * @brief Scale by a scalar.
           * @param v The scalar.
           * @return The scaled vector.
        """
    def __neg__(self) -> Vector3d_float:
        """
        *
           * @brief Negate the vector.
           * @return The negated vector.
        """
    def __repr__(self) -> str:
        ...
    def __rmul__(self, k: typing.SupportsFloat | typing.SupportsIndex) -> Vector3d_float:
        """
        k * v: the vector scaled.
        """
    def __setitem__(self, index: typing.SupportsInt | typing.SupportsIndex, value: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        Set the element at index.
        """
    def __sub__(self, rhs: Vector3d_float) -> Vector3d_float:
        """
        *
           * @brief Vector subtraction.
           * @param rhs The vector to subtract.
           * @return The difference.
        """
    def __truediv__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector3d_float:
        """
        *
           * @brief Divide by a scalar.
           * @param v The scalar. Dividing by 0 returns the vector unchanged.
           * @return The divided vector.
        """
    def angle(self, other: Vector3d_float) -> float:
        """
        *
           * @brief The unsigned angle between this vector and another.
           * @param other The other vector.
           * @return The angle in radians, in [0, pi]; 0 if either vector is zero.
           * @note Uses atan2 of the cross and dot products, which stays accurate for
           *       nearly parallel vectors (where acos of the dot product does not).
        """
    def cross(self, other: Vector3d_float) -> Vector3d_float:
        """
        *
           * @brief Cross product with another vector (right-handed: x cross y = z).
           * @param other The other vector.
           * @return this x other
        """
    def distance(self, other: Vector3d_float) -> float:
        """
        *
           * @brief Distance from this point to another.
           * @param other The other point.
           * @return ||this - other||, truncated for an integer vector (see magnitude()).
        """
    def dot(self, other: Vector3d_float) -> float:
        """
        *
           * @brief Dot product with another vector.
           * @param other The other vector.
           * @return this . other
        """
    def is_near(self, other: Vector3d_float, tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Whether this vector is within a tolerance of another, per element.
           * @param other The other vector.
           * @param tolerance The largest difference allowed in each element.
           * @return True if |this[i] - other[i]| <= tolerance for each i.
        """
    def magnitude(self) -> float:
        """
        *
           * @brief Returns vector magnitude: ||v||.
           * @return The magnitude. For a floating point vector, without overflow or
           *         underflow in between (std::hypot). For an integer vector, the square
           *         root truncated: Vector3i(1, 1, 1).magnitude() is 1.
        """
    def magnitude_squared(self) -> float:
        """
        *
           * @brief Returns vector magnitude squared: ||v||^2.
           * @return The magnitude squared.
        """
    def normalize(self) -> Vector3d_float:
        """
        *
           * @brief Normalize this vector in place (the zero vector stays zero).
           * @return This vector.
        """
    def normalized(self) -> Vector3d_float:
        """
        *
           * @brief Returns a unit vector in the direction of this one.
           * @return The normalized vector, or the zero vector if this vector is zero.
        """
    def projected_onto(self, onto: Vector3d_float) -> Vector3d_float:
        """
        *
           * @brief The component of this vector along another.
           * @param onto The vector to project onto.
           * @return (this . u) u, with u = onto normalized; the zero vector if \\p onto is zero.
        """
    def scaled(self, other: Vector3d_float) -> Vector3d_float:
        """
        *
           * @brief Element-wise (Hadamard) product.
           * @param other The other vector.
           * @return (x * other.x, y * other.y, z * other.z).
        """
    def to_array(self) -> typing.Annotated[list[float], "FixedSize(3)"]:
        """
        *
           * @brief The three values as an array.
           * @return {x, y, z}.
        """
    @typing.overload
    def x(self) -> float:
        """
        *
           * @brief Getter for the x value.
           * @return The current x value.
        """
    @typing.overload
    def x(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Setter for the x value.
           * @param v New value for \\c x.
        """
    @typing.overload
    def y(self) -> float:
        """
        *
           * @brief Getter for the y value.
           * @return The current y value.
        """
    @typing.overload
    def y(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Setter for the y value.
           * @param v New value for \\c y.
        """
    @typing.overload
    def z(self) -> float:
        """
        *
           * @brief Getter for the z value.
           * @return The current z value.
        """
    @typing.overload
    def z(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Setter for the z value.
           * @param v New value for \\c z.
        """
class Vector3d_double:
    """
    *
     * @brief Container representing a 3 dimensional vector.
     *
     * Provides getters/setters, an index operator, and vector / scalar math
     * utilities (dot and cross products, normalization, angles between vectors).
     *
     * Nothing here assumes a frame or a handedness: Quaternion (quaternion.hpp)
     * rotates these vectors in a right-handed frame, but a Vector3d is just three
     * numbers.
     *
     * \\section vector3d_ex1 Example
     * \\snippet math_example.cpp vector3d example
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    @staticmethod
    def unit_x() -> Vector3d_double:
        """
        / @brief The unit vector along X.
        """
    @staticmethod
    def unit_y() -> Vector3d_double:
        """
        / @brief The unit vector along Y.
        """
    @staticmethod
    def unit_z() -> Vector3d_double:
        """
        / @brief The unit vector along Z.
        """
    @staticmethod
    def zero() -> Vector3d_double:
        """
        / @brief The vector (0, 0, 0).
        """
    def __add__(self, rhs: Vector3d_double) -> Vector3d_double:
        """
        *
           * @brief Vector addition.
           * @param rhs The vector to add.
           * @return The sum.
        """
    def __copy__(self) -> Vector3d_double:
        ...
    def __deepcopy__(self, memo: dict) -> Vector3d_double:
        ...
    def __eq__(self, other: Vector3d_double) -> bool:  # type: ignore[override]
        """
        *
           * @brief Equality operator: every element equal.
           * @param other The vector to compare against.
           * @return True if each element of this vector equals the other's.
           * @note For floating point vectors, is_near() is usually what you want.
        """
    def __getitem__(self, index: typing.SupportsInt | typing.SupportsIndex) -> float:
        """
        The element at index (0 = x, 1 = y, 2 = z; -1 = z).
        """
    def __iadd__(self, rhs: Vector3d_double) -> Vector3d_double:
        """
        *
           * @brief Vector addition, in place.
           * @param rhs The vector to add.
           * @return This vector.
        """
    def __imul__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector3d_double:
        """
        *
           * @brief Scale by a scalar, in place.
           * @param v The scalar.
           * @return This vector.
        """
    @typing.overload
    def __init__(self, other: Vector3d_double) -> None:
        """
        A copy of another.
        """
    @typing.overload
    def __init__(self) -> None:
        """
        / @brief The vector (0, 0, 0). Not explicit, so a Vector3d member of a
        /        designated-initializer Config can be left out, or given as {}.
        """
    @typing.overload
    def __init__(self, x: typing.SupportsFloat | typing.SupportsIndex, y: typing.SupportsFloat | typing.SupportsIndex = 0, z: typing.SupportsFloat | typing.SupportsIndex = 0) -> None:
        """
        *
           * @brief Constructor from the three values.
           * @param x The starting X value.
           * @param y The starting Y value.
           * @param z The starting Z value.
        """
    @typing.overload
    def __init__(self, values: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(3)"]) -> None:
        """
        *
           * @brief Constructor from an array of three values.
           * @param values The X, Y and Z values, in that order.
        """
    def __isub__(self, rhs: Vector3d_double) -> Vector3d_double:
        """
        *
           * @brief Vector subtraction, in place.
           * @param rhs The vector to subtract.
           * @return This vector.
        """
    def __itruediv__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector3d_double:
        """
        *
           * @brief Divide by a scalar, in place.
           * @param v The scalar. Dividing by 0 leaves the vector unchanged.
           * @return This vector.
        """
    def __len__(self) -> int:
        """
        3: x, y and z.
        """
    def __mul__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector3d_double:
        """
        *
           * @brief Scale by a scalar.
           * @param v The scalar.
           * @return The scaled vector.
        """
    def __neg__(self) -> Vector3d_double:
        """
        *
           * @brief Negate the vector.
           * @return The negated vector.
        """
    def __repr__(self) -> str:
        ...
    def __rmul__(self, k: typing.SupportsFloat | typing.SupportsIndex) -> Vector3d_double:
        """
        k * v: the vector scaled.
        """
    def __setitem__(self, index: typing.SupportsInt | typing.SupportsIndex, value: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        Set the element at index.
        """
    def __sub__(self, rhs: Vector3d_double) -> Vector3d_double:
        """
        *
           * @brief Vector subtraction.
           * @param rhs The vector to subtract.
           * @return The difference.
        """
    def __truediv__(self, v: typing.SupportsFloat | typing.SupportsIndex) -> Vector3d_double:
        """
        *
           * @brief Divide by a scalar.
           * @param v The scalar. Dividing by 0 returns the vector unchanged.
           * @return The divided vector.
        """
    def angle(self, other: Vector3d_double) -> float:
        """
        *
           * @brief The unsigned angle between this vector and another.
           * @param other The other vector.
           * @return The angle in radians, in [0, pi]; 0 if either vector is zero.
           * @note Uses atan2 of the cross and dot products, which stays accurate for
           *       nearly parallel vectors (where acos of the dot product does not).
        """
    def cross(self, other: Vector3d_double) -> Vector3d_double:
        """
        *
           * @brief Cross product with another vector (right-handed: x cross y = z).
           * @param other The other vector.
           * @return this x other
        """
    def distance(self, other: Vector3d_double) -> float:
        """
        *
           * @brief Distance from this point to another.
           * @param other The other point.
           * @return ||this - other||, truncated for an integer vector (see magnitude()).
        """
    def dot(self, other: Vector3d_double) -> float:
        """
        *
           * @brief Dot product with another vector.
           * @param other The other vector.
           * @return this . other
        """
    def is_near(self, other: Vector3d_double, tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Whether this vector is within a tolerance of another, per element.
           * @param other The other vector.
           * @param tolerance The largest difference allowed in each element.
           * @return True if |this[i] - other[i]| <= tolerance for each i.
        """
    def magnitude(self) -> float:
        """
        *
           * @brief Returns vector magnitude: ||v||.
           * @return The magnitude. For a floating point vector, without overflow or
           *         underflow in between (std::hypot). For an integer vector, the square
           *         root truncated: Vector3i(1, 1, 1).magnitude() is 1.
        """
    def magnitude_squared(self) -> float:
        """
        *
           * @brief Returns vector magnitude squared: ||v||^2.
           * @return The magnitude squared.
        """
    def normalize(self) -> Vector3d_double:
        """
        *
           * @brief Normalize this vector in place (the zero vector stays zero).
           * @return This vector.
        """
    def normalized(self) -> Vector3d_double:
        """
        *
           * @brief Returns a unit vector in the direction of this one.
           * @return The normalized vector, or the zero vector if this vector is zero.
        """
    def projected_onto(self, onto: Vector3d_double) -> Vector3d_double:
        """
        *
           * @brief The component of this vector along another.
           * @param onto The vector to project onto.
           * @return (this . u) u, with u = onto normalized; the zero vector if \\p onto is zero.
        """
    def scaled(self, other: Vector3d_double) -> Vector3d_double:
        """
        *
           * @brief Element-wise (Hadamard) product.
           * @param other The other vector.
           * @return (x * other.x, y * other.y, z * other.z).
        """
    def to_array(self) -> typing.Annotated[list[float], "FixedSize(3)"]:
        """
        *
           * @brief The three values as an array.
           * @return {x, y, z}.
        """
    @typing.overload
    def x(self) -> float:
        """
        *
           * @brief Getter for the x value.
           * @return The current x value.
        """
    @typing.overload
    def x(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Setter for the x value.
           * @param v New value for \\c x.
        """
    @typing.overload
    def y(self) -> float:
        """
        *
           * @brief Getter for the y value.
           * @return The current y value.
        """
    @typing.overload
    def y(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Setter for the y value.
           * @param v New value for \\c y.
        """
    @typing.overload
    def z(self) -> float:
        """
        *
           * @brief Getter for the z value.
           * @return The current z value.
        """
    @typing.overload
    def z(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Setter for the z value.
           * @param v New value for \\c z.
        """
class EulerAngles_float:
    """
    / @brief Roll, pitch and yaw, in radians (see Quaternion's conventions): about
    /        the fixed x, y and z axes, applied to a vector in that order (roll
    /        first, yaw last); the same as intrinsic Z-Y-X, yaw first about the
    /        body's z.
    """
    def __init__(self, roll: typing.SupportsFloat | typing.SupportsIndex = 0.0, pitch: typing.SupportsFloat | typing.SupportsIndex = 0.0, yaw: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def pitch(self) -> float:
        """
        /< About y.
        """
    @pitch.setter
    def pitch(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def roll(self) -> float:
        """
        /< About x, applied first.
        """
    @roll.setter
    def roll(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def yaw(self) -> float:
        """
        /< About z, applied last.
        """
    @yaw.setter
    def yaw(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class EulerAngles_double:
    """
    / @brief Roll, pitch and yaw, in radians (see Quaternion's conventions): about
    /        the fixed x, y and z axes, applied to a vector in that order (roll
    /        first, yaw last); the same as intrinsic Z-Y-X, yaw first about the
    /        body's z.
    """
    def __init__(self, roll: typing.SupportsFloat | typing.SupportsIndex = 0.0, pitch: typing.SupportsFloat | typing.SupportsIndex = 0.0, yaw: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def pitch(self) -> float:
        """
        /< About y.
        """
    @pitch.setter
    def pitch(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def roll(self) -> float:
        """
        /< About x, applied first.
        """
    @roll.setter
    def roll(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def yaw(self) -> float:
        """
        /< About z, applied last.
        """
    @yaw.setter
    def yaw(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class AxisAngle_float:
    """
    / @brief A rotation as an axis and an angle.
    """
    def __init__(self, axis: Vector3d_float = ..., angle: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def angle(self) -> float:
        """
        /< Radians, in [0, pi].
        """
    @angle.setter
    def angle(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def axis(self) -> Vector3d_float:
        """
        /< Unit axis; unit_x() for the identity.
        """
    @axis.setter
    def axis(self, arg0: Vector3d_float) -> None:
        ...
class AxisAngle_double:
    """
    / @brief A rotation as an axis and an angle.
    """
    def __init__(self, axis: Vector3d_double = ..., angle: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def angle(self) -> float:
        """
        /< Radians, in [0, pi].
        """
    @angle.setter
    def angle(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def axis(self) -> Vector3d_double:
        """
        /< Unit axis; unit_x() for the identity.
        """
    @axis.setter
    def axis(self, arg0: Vector3d_double) -> None:
        ...
class SwingTwist_float:
    """
    / @brief A rotation split into a swing (about an axis perpendicular to a
    /        given direction) and a twist (about that direction), as swing * twist.
    """
    def __init__(self, swing: Quaternion_float = ..., twist: Quaternion_float = ...) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def swing(self) -> Quaternion_float:
        """
        /< The part that tilts the direction.
        """
    @swing.setter
    def swing(self, arg0: Quaternion_float) -> None:
        ...
    @property
    def twist(self) -> Quaternion_float:
        """
        /< The part about the direction.
        """
    @twist.setter
    def twist(self, arg0: Quaternion_float) -> None:
        ...
class SwingTwist_double:
    """
    / @brief A rotation split into a swing (about an axis perpendicular to a
    /        given direction) and a twist (about that direction), as swing * twist.
    """
    def __init__(self, swing: Quaternion_double = ..., twist: Quaternion_double = ...) -> None:
        ...
    def __repr__(self) -> str:
        ...
    @property
    def swing(self) -> Quaternion_double:
        """
        /< The part that tilts the direction.
        """
    @swing.setter
    def swing(self, arg0: Quaternion_double) -> None:
        ...
    @property
    def twist(self) -> Quaternion_double:
        """
        /< The part about the direction.
        """
    @twist.setter
    def twist(self, arg0: Quaternion_double) -> None:
        ...
class Quaternion_float:
    """
    *
     * @brief A rotation in 3D, as a unit quaternion.
     *
     * Conventions (the ones ROS uses, REP-103):
     * - Hamilton quaternions, stored and constructed as (w, x, y, z), w the scalar part.
     * - The frame is right-handed and a positive angle turns counter-clockwise looking
     *   down the axis (right-hand rule).
     * - Rotations are active: rotate(v) turns the vector v, computing q v q*.
     * - Composition: (a * b).rotate(v) == a.rotate(b.rotate(v)), b applied first. With
     *   frames, if q_ab takes vectors in frame b to frame a, then q_ac = q_ab * q_bc.
     * - Euler angles are roll (about x), pitch (about y) and yaw (about z), applied as
     *   intrinsic Z-Y-X: from_euler(roll, pitch, yaw) == yaw about z * pitch about y * roll about x.
     *
     * The operations that build a rotation return a unit quaternion. Multiplying
     * unit quaternions keeps them (nearly) unit; call normalize() now and then when
     * integrating, as integrated() does.
     *
     * \\section quaternion_ex1 Example
     * \\snippet math_example.cpp quaternion example
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    @staticmethod
    @typing.overload
    def from_axis_angle(axis: Vector3d_float, angle: typing.SupportsFloat | typing.SupportsIndex) -> Quaternion_float:
        """
        *
           * @brief A rotation of an angle about an axis.
           * @param axis The axis; need not be unit length. The zero vector gives the identity.
           * @param angle The angle in radians, counter-clockwise looking down the axis.
           * @return The rotation.
        """
    @staticmethod
    @typing.overload
    def from_axis_angle(aa: AxisAngle_float) -> Quaternion_float:
        """
        / @brief A rotation from an axis and an angle (see from_axis_angle(axis, angle)).
        """
    @staticmethod
    @typing.overload
    def from_euler(roll: typing.SupportsFloat | typing.SupportsIndex, pitch: typing.SupportsFloat | typing.SupportsIndex, yaw: typing.SupportsFloat | typing.SupportsIndex) -> Quaternion_float:
        """
        *
           * @brief A rotation from roll, pitch and yaw (intrinsic Z-Y-X, as ROS's tf2 setRPY).
           * @param roll Radians about x.
           * @param pitch Radians about y.
           * @param yaw Radians about z.
           * @return yaw * pitch * roll.
        """
    @staticmethod
    @typing.overload
    def from_euler(e: EulerAngles_float) -> Quaternion_float:
        """
        *
           * @brief A rotation from roll, pitch and yaw.
           * @param e The angles.
           * @return yaw * pitch * roll.
        """
    @staticmethod
    def from_rotation_matrix(m: typing.Annotated[collections.abc.Sequence[typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(3)"]], "FixedSize(3)"]) -> Quaternion_float:
        """
        *
           * @brief A rotation from a rotation matrix (row-major; columns are the rotated axes).
           * @param m A proper rotation matrix.
           * @return The rotation.
        """
    @staticmethod
    def from_rotation_vector(rotation_vector: Vector3d_float) -> Quaternion_float:
        """
        *
           * @brief A rotation from a rotation vector: its direction the axis, its length the angle.
           * @param rotation_vector Axis times angle (radians).
           * @return The rotation.
        """
    @staticmethod
    def from_two_vectors(from_: Vector3d_float, to: Vector3d_float) -> Quaternion_float:
        """
        *
           * @brief The smallest rotation that turns one direction into another.
           * @param from The direction to turn; need not be unit length.
           * @param to The direction to turn it to; need not be unit length.
           * @return The rotation q with q.rotate(from) parallel to \\p to. For opposite
           *         directions (to within the type's precision), a half turn about an
           *         axis perpendicular to \\p from. The identity if either vector is zero.
           * @note With \\p from the measured gravity direction in a body frame (the
           *       accelerometer at rest) and \\p to the world's down, this is the body's
           *       tilt: a turn about a horizontal axis, with no twist about the vertical
           *       (its Euler yaw is generally not 0 once it tilts, though).
        """
    @staticmethod
    def identity() -> Quaternion_float:
        """
        / @brief The identity rotation.
        """
    @staticmethod
    def slerp(a: Quaternion_float, b: Quaternion_float, t: typing.SupportsFloat | typing.SupportsIndex) -> Quaternion_float:
        """
        *
           * @brief Spherical linear interpolation, the shorter way round.
           * @param a The rotation at t = 0.
           * @param b The rotation at t = 1.
           * @param t The fraction, usually in [0, 1].
           * @return The interpolated unit rotation.
        """
    def __copy__(self) -> Quaternion_float:
        ...
    def __deepcopy__(self, memo: dict) -> Quaternion_float:
        ...
    def __eq__(self, other: Quaternion_float) -> bool:  # type: ignore[override]
        """
        / @brief Every part equal. Note q and -q are the same rotation: see angle_to().
        """
    def __imul__(self, rhs: Quaternion_float) -> Quaternion_float:  # type: ignore[misc]
        """
        / @brief The Hamilton product, in place: *this = *this * rhs.
        """
    @typing.overload
    def __init__(self, other: Quaternion_float) -> None:
        """
        A copy of another.
        """
    @typing.overload
    def __init__(self) -> None:
        """
        / @brief The identity rotation. Not explicit, so a Quaternion member of a
        /        designated-initializer Config can be left out, or given as {}.
        """
    @typing.overload
    def __init__(self, w: typing.SupportsFloat | typing.SupportsIndex, x: typing.SupportsFloat | typing.SupportsIndex = 0, y: typing.SupportsFloat | typing.SupportsIndex = 0, z: typing.SupportsFloat | typing.SupportsIndex = 0) -> None:
        """
        *
           * @brief Constructor from the four parts.
           * @param w The scalar part.
           * @param x The x part of the vector part.
           * @param y The y part of the vector part.
           * @param z The z part of the vector part.
           * @note The values are taken as given, not normalized.
        """
    @typing.overload
    def __mul__(self, rhs: Quaternion_float) -> Quaternion_float:
        """
        / @brief The Hamilton product: (*this * rhs) applies rhs first, then *this.
        """
    @typing.overload
    def __mul__(self, v: Vector3d_float) -> Vector3d_float:
        """
        / @brief Rotate a vector (see rotate()).
        """
    def __neg__(self) -> Quaternion_float:
        """
        / @brief The same rotation, sign flipped: -q turns as q does.
        """
    def __repr__(self) -> str:
        ...
    def angle_to(self, other: Quaternion_float) -> float:
        """
        *
           * @brief The angle of the rotation that takes this one to another.
           * @param other The other rotation.
           * @return Radians in [0, pi]; 0 for the same rotation, whatever the signs.
        """
    def conjugate(self) -> Quaternion_float:
        """
        / @brief The conjugate (w, -x, -y, -z): the inverse rotation for a unit quaternion.
        """
    def dot(self, o: Quaternion_float) -> float:
        """
        / @brief The 4D dot product.
        """
    def integrated(self, body_rate: Vector3d_float, dt: typing.SupportsFloat | typing.SupportsIndex) -> Quaternion_float:
        """
        *
           * @brief This rotation advanced by a body-frame angular velocity over a step.
           * @param body_rate Angular velocity in the rotated (body) frame, rad/s, as a gyroscope reads it.
           * @param dt The step, seconds.
           * @return (*this * exp(body_rate * dt / 2)), normalized.
        """
    def inverse(self) -> Quaternion_float:
        """
        / @brief The inverse; for a unit quaternion the conjugate. The identity if this one is zero.
        """
    def is_near(self, other: Quaternion_float, tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Whether this quaternion is within a tolerance of another, per part.
           * @param other The other quaternion.
           * @param tolerance The largest difference allowed in each part.
           * @return True if each part is within \\p tolerance. q and -q are not near
           *         each other here; compare rotations with angle_to().
        """
    def norm(self) -> float:
        """
        / @brief The norm (1 for a rotation), without overflow or underflow in
        /        between for very large or very small parts.
        """
    def norm_squared(self) -> float:
        """
        / @brief The squared norm.
        """
    def normalize(self) -> Quaternion_float:
        """
        / @brief Normalize in place (see normalized()). @return This quaternion.
        """
    def normalized(self) -> Quaternion_float:
        """
        *
           * @brief This quaternion scaled to unit length.
           * @return The unit quaternion, or the identity if this one is zero. All of it is not a number
           *         if any part of this one is not, or is infinite.
        """
    def rotate(self, v: Vector3d_float) -> Vector3d_float:
        """
        *
           * @brief Rotate a vector: q v q*, for a unit quaternion.
           * @param v The vector.
           * @return The rotated vector.
        """
    def swing_twist(self, direction: Vector3d_float) -> SwingTwist_float:
        """
        *
           * @brief Split this rotation into a swing and a twist about a direction: *this == swing * twist.
           * @param direction The twist axis, in the frame the rotation acts on; need not be unit length.
           * @return The twist (about \\p direction) and the swing (about an axis
           *         perpendicular to it). For direction = up, the swing is the tilt and
           *         the twist the turn about the vertical: the heading for a level body,
           *         but not the Euler yaw once it tilts. A zero \\p direction gives this
           *         rotation as the swing and the identity as the twist.
        """
    def to_axis_angle(self) -> AxisAngle_float:
        """
        *
           * @brief The rotation as an axis and an angle.
           * @return The axis (unit) and angle in [0, pi]; for the identity, unit_x() and 0.
        """
    def to_euler(self) -> EulerAngles_float:
        """
        *
           * @brief Roll, pitch and yaw (intrinsic Z-Y-X, as ROS's tf2 getRPY).
           * @return The angles: roll and yaw in [-pi, pi], pitch in [-pi/2, pi/2].
           *         from_euler() of them gives back this rotation to within a few ULPs,
           *         at every pitch.
           * @note At pitch = +-pi/2 (gimbal lock) roll and yaw are not unique: roll is
           *       then 0 and yaw carries the whole turn about z. Beside the lock, roll
           *       and yaw each depend sharply on the rotation, though together they
           *       still reproduce it.
        """
    def to_rotation_matrix(self) -> typing.Annotated[list[typing.Annotated[list[float], "FixedSize(3)"]], "FixedSize(3)"]:
        """
        / @brief The rotation matrix (row-major; columns are the rotated x, y and z axes).
        """
    def to_rotation_vector(self) -> Vector3d_float:
        """
        / @brief The rotation vector: axis times angle (radians), the angle in [0, pi].
        /        Exact for small rotations too (no cut-off below some angle).
        """
    def vec(self) -> Vector3d_float:
        """
        / @brief The vector part (x, y, z).
        """
    @typing.overload
    def w(self) -> float:
        """
        / @brief The scalar part.
        """
    @typing.overload
    def w(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        / @brief Set the scalar part.
        """
    @typing.overload
    def x(self) -> float:
        """
        / @brief The x part of the vector part.
        """
    @typing.overload
    def x(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        / @brief Set the x part of the vector part.
        """
    @typing.overload
    def y(self) -> float:
        """
        / @brief The y part of the vector part.
        """
    @typing.overload
    def y(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        / @brief Set the y part of the vector part.
        """
    @typing.overload
    def z(self) -> float:
        """
        / @brief The z part of the vector part.
        """
    @typing.overload
    def z(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        / @brief Set the z part of the vector part.
        """
class Quaternion_double:
    """
    *
     * @brief A rotation in 3D, as a unit quaternion.
     *
     * Conventions (the ones ROS uses, REP-103):
     * - Hamilton quaternions, stored and constructed as (w, x, y, z), w the scalar part.
     * - The frame is right-handed and a positive angle turns counter-clockwise looking
     *   down the axis (right-hand rule).
     * - Rotations are active: rotate(v) turns the vector v, computing q v q*.
     * - Composition: (a * b).rotate(v) == a.rotate(b.rotate(v)), b applied first. With
     *   frames, if q_ab takes vectors in frame b to frame a, then q_ac = q_ab * q_bc.
     * - Euler angles are roll (about x), pitch (about y) and yaw (about z), applied as
     *   intrinsic Z-Y-X: from_euler(roll, pitch, yaw) == yaw about z * pitch about y * roll about x.
     *
     * The operations that build a rotation return a unit quaternion. Multiplying
     * unit quaternions keeps them (nearly) unit; call normalize() now and then when
     * integrating, as integrated() does.
     *
     * \\section quaternion_ex1 Example
     * \\snippet math_example.cpp quaternion example
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    @staticmethod
    @typing.overload
    def from_axis_angle(axis: Vector3d_double, angle: typing.SupportsFloat | typing.SupportsIndex) -> Quaternion_double:
        """
        *
           * @brief A rotation of an angle about an axis.
           * @param axis The axis; need not be unit length. The zero vector gives the identity.
           * @param angle The angle in radians, counter-clockwise looking down the axis.
           * @return The rotation.
        """
    @staticmethod
    @typing.overload
    def from_axis_angle(aa: AxisAngle_double) -> Quaternion_double:
        """
        / @brief A rotation from an axis and an angle (see from_axis_angle(axis, angle)).
        """
    @staticmethod
    @typing.overload
    def from_euler(roll: typing.SupportsFloat | typing.SupportsIndex, pitch: typing.SupportsFloat | typing.SupportsIndex, yaw: typing.SupportsFloat | typing.SupportsIndex) -> Quaternion_double:
        """
        *
           * @brief A rotation from roll, pitch and yaw (intrinsic Z-Y-X, as ROS's tf2 setRPY).
           * @param roll Radians about x.
           * @param pitch Radians about y.
           * @param yaw Radians about z.
           * @return yaw * pitch * roll.
        """
    @staticmethod
    @typing.overload
    def from_euler(e: EulerAngles_double) -> Quaternion_double:
        """
        *
           * @brief A rotation from roll, pitch and yaw.
           * @param e The angles.
           * @return yaw * pitch * roll.
        """
    @staticmethod
    def from_rotation_matrix(m: typing.Annotated[collections.abc.Sequence[typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(3)"]], "FixedSize(3)"]) -> Quaternion_double:
        """
        *
           * @brief A rotation from a rotation matrix (row-major; columns are the rotated axes).
           * @param m A proper rotation matrix.
           * @return The rotation.
        """
    @staticmethod
    def from_rotation_vector(rotation_vector: Vector3d_double) -> Quaternion_double:
        """
        *
           * @brief A rotation from a rotation vector: its direction the axis, its length the angle.
           * @param rotation_vector Axis times angle (radians).
           * @return The rotation.
        """
    @staticmethod
    def from_two_vectors(from_: Vector3d_double, to: Vector3d_double) -> Quaternion_double:
        """
        *
           * @brief The smallest rotation that turns one direction into another.
           * @param from The direction to turn; need not be unit length.
           * @param to The direction to turn it to; need not be unit length.
           * @return The rotation q with q.rotate(from) parallel to \\p to. For opposite
           *         directions (to within the type's precision), a half turn about an
           *         axis perpendicular to \\p from. The identity if either vector is zero.
           * @note With \\p from the measured gravity direction in a body frame (the
           *       accelerometer at rest) and \\p to the world's down, this is the body's
           *       tilt: a turn about a horizontal axis, with no twist about the vertical
           *       (its Euler yaw is generally not 0 once it tilts, though).
        """
    @staticmethod
    def identity() -> Quaternion_double:
        """
        / @brief The identity rotation.
        """
    @staticmethod
    def slerp(a: Quaternion_double, b: Quaternion_double, t: typing.SupportsFloat | typing.SupportsIndex) -> Quaternion_double:
        """
        *
           * @brief Spherical linear interpolation, the shorter way round.
           * @param a The rotation at t = 0.
           * @param b The rotation at t = 1.
           * @param t The fraction, usually in [0, 1].
           * @return The interpolated unit rotation.
        """
    def __copy__(self) -> Quaternion_double:
        ...
    def __deepcopy__(self, memo: dict) -> Quaternion_double:
        ...
    def __eq__(self, other: Quaternion_double) -> bool:  # type: ignore[override]
        """
        / @brief Every part equal. Note q and -q are the same rotation: see angle_to().
        """
    def __imul__(self, rhs: Quaternion_double) -> Quaternion_double:  # type: ignore[misc]
        """
        / @brief The Hamilton product, in place: *this = *this * rhs.
        """
    @typing.overload
    def __init__(self, other: Quaternion_double) -> None:
        """
        A copy of another.
        """
    @typing.overload
    def __init__(self) -> None:
        """
        / @brief The identity rotation. Not explicit, so a Quaternion member of a
        /        designated-initializer Config can be left out, or given as {}.
        """
    @typing.overload
    def __init__(self, w: typing.SupportsFloat | typing.SupportsIndex, x: typing.SupportsFloat | typing.SupportsIndex = 0, y: typing.SupportsFloat | typing.SupportsIndex = 0, z: typing.SupportsFloat | typing.SupportsIndex = 0) -> None:
        """
        *
           * @brief Constructor from the four parts.
           * @param w The scalar part.
           * @param x The x part of the vector part.
           * @param y The y part of the vector part.
           * @param z The z part of the vector part.
           * @note The values are taken as given, not normalized.
        """
    @typing.overload
    def __mul__(self, rhs: Quaternion_double) -> Quaternion_double:
        """
        / @brief The Hamilton product: (*this * rhs) applies rhs first, then *this.
        """
    @typing.overload
    def __mul__(self, v: Vector3d_double) -> Vector3d_double:
        """
        / @brief Rotate a vector (see rotate()).
        """
    def __neg__(self) -> Quaternion_double:
        """
        / @brief The same rotation, sign flipped: -q turns as q does.
        """
    def __repr__(self) -> str:
        ...
    def angle_to(self, other: Quaternion_double) -> float:
        """
        *
           * @brief The angle of the rotation that takes this one to another.
           * @param other The other rotation.
           * @return Radians in [0, pi]; 0 for the same rotation, whatever the signs.
        """
    def conjugate(self) -> Quaternion_double:
        """
        / @brief The conjugate (w, -x, -y, -z): the inverse rotation for a unit quaternion.
        """
    def dot(self, o: Quaternion_double) -> float:
        """
        / @brief The 4D dot product.
        """
    def integrated(self, body_rate: Vector3d_double, dt: typing.SupportsFloat | typing.SupportsIndex) -> Quaternion_double:
        """
        *
           * @brief This rotation advanced by a body-frame angular velocity over a step.
           * @param body_rate Angular velocity in the rotated (body) frame, rad/s, as a gyroscope reads it.
           * @param dt The step, seconds.
           * @return (*this * exp(body_rate * dt / 2)), normalized.
        """
    def inverse(self) -> Quaternion_double:
        """
        / @brief The inverse; for a unit quaternion the conjugate. The identity if this one is zero.
        """
    def is_near(self, other: Quaternion_double, tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Whether this quaternion is within a tolerance of another, per part.
           * @param other The other quaternion.
           * @param tolerance The largest difference allowed in each part.
           * @return True if each part is within \\p tolerance. q and -q are not near
           *         each other here; compare rotations with angle_to().
        """
    def norm(self) -> float:
        """
        / @brief The norm (1 for a rotation), without overflow or underflow in
        /        between for very large or very small parts.
        """
    def norm_squared(self) -> float:
        """
        / @brief The squared norm.
        """
    def normalize(self) -> Quaternion_double:
        """
        / @brief Normalize in place (see normalized()). @return This quaternion.
        """
    def normalized(self) -> Quaternion_double:
        """
        *
           * @brief This quaternion scaled to unit length.
           * @return The unit quaternion, or the identity if this one is zero. All of it is not a number
           *         if any part of this one is not, or is infinite.
        """
    def rotate(self, v: Vector3d_double) -> Vector3d_double:
        """
        *
           * @brief Rotate a vector: q v q*, for a unit quaternion.
           * @param v The vector.
           * @return The rotated vector.
        """
    def swing_twist(self, direction: Vector3d_double) -> SwingTwist_double:
        """
        *
           * @brief Split this rotation into a swing and a twist about a direction: *this == swing * twist.
           * @param direction The twist axis, in the frame the rotation acts on; need not be unit length.
           * @return The twist (about \\p direction) and the swing (about an axis
           *         perpendicular to it). For direction = up, the swing is the tilt and
           *         the twist the turn about the vertical: the heading for a level body,
           *         but not the Euler yaw once it tilts. A zero \\p direction gives this
           *         rotation as the swing and the identity as the twist.
        """
    def to_axis_angle(self) -> AxisAngle_double:
        """
        *
           * @brief The rotation as an axis and an angle.
           * @return The axis (unit) and angle in [0, pi]; for the identity, unit_x() and 0.
        """
    def to_euler(self) -> EulerAngles_double:
        """
        *
           * @brief Roll, pitch and yaw (intrinsic Z-Y-X, as ROS's tf2 getRPY).
           * @return The angles: roll and yaw in [-pi, pi], pitch in [-pi/2, pi/2].
           *         from_euler() of them gives back this rotation to within a few ULPs,
           *         at every pitch.
           * @note At pitch = +-pi/2 (gimbal lock) roll and yaw are not unique: roll is
           *       then 0 and yaw carries the whole turn about z. Beside the lock, roll
           *       and yaw each depend sharply on the rotation, though together they
           *       still reproduce it.
        """
    def to_rotation_matrix(self) -> typing.Annotated[list[typing.Annotated[list[float], "FixedSize(3)"]], "FixedSize(3)"]:
        """
        / @brief The rotation matrix (row-major; columns are the rotated x, y and z axes).
        """
    def to_rotation_vector(self) -> Vector3d_double:
        """
        / @brief The rotation vector: axis times angle (radians), the angle in [0, pi].
        /        Exact for small rotations too (no cut-off below some angle).
        """
    def vec(self) -> Vector3d_double:
        """
        / @brief The vector part (x, y, z).
        """
    @typing.overload
    def w(self) -> float:
        """
        / @brief The scalar part.
        """
    @typing.overload
    def w(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        / @brief Set the scalar part.
        """
    @typing.overload
    def x(self) -> float:
        """
        / @brief The x part of the vector part.
        """
    @typing.overload
    def x(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        / @brief Set the x part of the vector part.
        """
    @typing.overload
    def y(self) -> float:
        """
        / @brief The y part of the vector part.
        """
    @typing.overload
    def y(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        / @brief Set the y part of the vector part.
        """
    @typing.overload
    def z(self) -> float:
        """
        / @brief The z part of the vector part.
        """
    @typing.overload
    def z(self, v: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        / @brief Set the z part of the vector part.
        """
class Bezier_espp_Vector2f:
    """
    *
     * @brief Implements rational / weighted and unweighted cubic bezier curves
     *        between control points.
     * @note See https://pomax.github.io/bezierinfo/ for information on bezier
     *       curves.
     * @note Template class which can be used individually on floating point
     *       values directly or on containers such as Vector2d<float>.
     * @tparam T The type of the control points, e.g. float or Vector2d<float>.
     * @note The bezier curve is defined by 4 control points, P0, P1, P2, P3.
     *      The curve is defined by the equation:
     *      \\f$B(t) = (1-t)^3 * P0 + 3 * (1-t)^2 * t * P1 + 3 * (1-t) * t^2 * P2 + t^3 * P3\\f$
     *      where t is the evaluation parameter, [0, 1].
     *
     * @note The weighted bezier curve is defined by 4 control points, P0, P1, P2, P3
     *      and 4 weights, W0, W1, W2, W3.
     *      The curve is defined by the equation:
     *      \\f$B(t) = (W0 * (1-t)^3 * P0 + W1 * 3 * (1-t)^2 * t * P1 + W2 * 3 * (1-t) * t^2 * P2 + W3 *
     * t^3 * P3) / (W0 + W1 + W2 + W3)\\f$ where t is the evaluation parameter, [0, 1].
     *
     * \\section bezier_ex1 Example
     * \\snippet math_example.cpp bezier example
    """
    class Config:
        """
        *
           * @brief Unweighted cubic bezier configuration for 4 control points.
        """
        def __init__(self) -> None:
            ...
        @property
        def control_points(self) -> typing.Annotated[list[Vector2d_float], "FixedSize(4)"]:
            """
            /< Array of 4 control points
            """
        @control_points.setter
        def control_points(self, arg0: typing.Annotated[collections.abc.Sequence[Vector2d_float], "FixedSize(4)"]) -> None:
            ...
    class WeightedConfig:
        """
        *
           * @brief Weighted cubic bezier configuration for 4 control points with
           *        individual weights.
        """
        def __init__(self) -> None:
            ...
        @property
        def control_points(self) -> typing.Annotated[list[Vector2d_float], "FixedSize(4)"]:
            """
            /< Array of 4 control points
            """
        @control_points.setter
        def control_points(self, arg0: typing.Annotated[collections.abc.Sequence[Vector2d_float], "FixedSize(4)"]) -> None:
            ...
        @property
        def weights(self) -> typing.Annotated[list[float], "FixedSize(4)"]:
            """
            /< Array of 4 weights, default is array of 1.0
            """
        @weights.setter
        def weights(self, arg0: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(4)"]) -> None:
            ...
    def __call__(self, t: typing.SupportsFloat | typing.SupportsIndex) -> Vector2d_float:
        """
        *
           * @brief Evaluate the bezier at \\p t.
           * @note Convienience wrapper around the at() method.
           * @param t The evaluation parameter, [0, 1].
           * @return The bezier evaluated at \\p t.
        """
    @typing.overload
    def __init__(self, arg0: Bezier_espp_Vector2f.Config) -> None:
        ...
    @typing.overload
    def __init__(self, arg0: Bezier_espp_Vector2f.WeightedConfig) -> None:
        ...
class Gaussian:
    """
    *
     * @brief Implements a gaussian function
     *        \\f$y(t)=\\alpha\\exp(-\\frac{(t-\\beta)^2}{2\\gamma^2})\\f$.
     * @details Alows you to store the alpha, beta, and gamma coefficients as well
     *          as update them dynamically.
     *
     * \\section gaussian_ex1 Example
     * \\snippet math_example.cpp gaussian example
     * \\section gaussian_ex2 Fade-In/Fade-Out Example
     * \\snippet math_example.cpp gaussian fade in fade out example
    """
    class Config:
        """
        *
           * @brief Configuration structure for initializing the gaussian.
        """
        __hash__: typing.ClassVar[None]  # type: ignore[assignment]
        def __eq__(self, rhs: Gaussian.Config) -> bool:  # type: ignore[override]
            ...
        def __init__(self, gamma: typing.SupportsFloat | typing.SupportsIndex = 0.0, alpha: typing.SupportsFloat | typing.SupportsIndex = 1.0, beta: typing.SupportsFloat | typing.SupportsIndex = 0.5) -> None:
            ...
        @property
        def alpha(self) -> float:
            """
            /< Max amplitude of the gaussian output, defautls to 1.0.
            """
        @alpha.setter
        def alpha(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def beta(self) -> float:
            """
            /< Beta value for the gaussian, default to be symmetric at 0.5 in range [0,1].
            """
        @beta.setter
        def beta(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def gamma(self) -> float:
            """
            /< Slope of the gaussian, range [0, 1]. 0 is more of a thin spike from 0 up to max output (alpha), 1 is more of a small wave around the max output (alpha).
            """
        @gamma.setter
        def gamma(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __call__(self, t: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        *
           * @brief Evaluate the gaussian at \\p t.
           * @note Convienience wrapper around the at() method.
           * @param t The evaluation parameter, [0, 1].
           * @return The gaussian evaluated at \\p t.
        """
    def __init__(self, arg0: Gaussian.Config) -> None:
        ...
    def get_alpha(self) -> float:
        """
        *
           * @brief Get the alpha value.
           * @return The alpha value.
        """
    def get_beta(self) -> float:
        """
        *
           * @brief Get the beta value.
           * @return The beta value.
        """
    def get_config(self) -> Gaussian.Config:
        """
        *
           * @brief Get the current configuration of the gaussian.
           * @return The current configuration.
        """
    def get_gamma(self) -> float:
        """
        *
           * @brief Get the gamma value.
           * @return The gamma value.
        """
    def set_alpha(self, alpha: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Set the alpha value.
           * @param alpha The new alpha value.
        """
    def set_beta(self, beta: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Set the beta value.
           * @param beta The new beta value.
        """
    def set_config(self, config: Gaussian.Config) -> None:
        """
        *
           * @brief Set the configuration of the gaussian.
           * @param config The new configuration.
        """
    def set_gamma(self, gamma: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Set the gamma value.
           * @param gamma The new gamma value.
        """
    def update(self, config: Gaussian.Config) -> None:
        """
        *
           * @brief Update the gaussian configuration.
           * @param config The new configuration.
        """
class RangeMapper_int:
    """
    *
     * @brief Template class for converting a value from an uncentered [minimum,
     *        maximum] range into a centered output range (default [-1,1]). If
     *        provided a non-zero deadband, it will convert all values within
     *        [center-deadband, center+deadband] to be the configured
     *        output_center (default 0).
     *
     *        The RangeMapper can be optionally configured to invert the input,
     *        so that it will compute the input w.r.t. the configured min/max of
     *        the input range when mapping to the output range - this will mean
     *        that a values within the ranges [minimum, minimum+deadband] and
     *        [maximum-deadband, maximum] will all map to the output_center and
     *        the input center will map to both output_max and output_min
     *        depending on the sign of the input.
     *
     * @tparam T Numeric type to use for the input and output values.
     *
     * @note When inverting the input range, you are introducing a discontinuity
     *       between the input distribution and the output distribution at the
     *       input center. Noise around the input's center value will create
     *       oscillations in the output which will jump between output maximum
     *       and output minimum. Therefore it is advised to use \\p invert_input
     *       sparignly, and to set the values robustly.
     *
     *        The RangeMapper can be optionally configured to invert the output,
     *        so that after converting from the input range to the output range,
     *        it will flip the sign on the output.
     *
     * \\section range_mapper_ex1 Example
     * \\snippet math_example.cpp range_mapper example
    """
    class Config:
        """
        *
           *  @brief Configuration for the input uncentered range with optional
           *  values for the centered output range, default values of 0 output center
           *  and 1 output range provide a default output range between [-1, 1].
        """
        def __init__(self, center: typing.SupportsInt | typing.SupportsIndex = 0, center_deadband: typing.SupportsInt | typing.SupportsIndex = 0, minimum: typing.SupportsInt | typing.SupportsIndex = 0, maximum: typing.SupportsInt | typing.SupportsIndex = 0, range_deadband: typing.SupportsInt | typing.SupportsIndex = 0, output_center: typing.SupportsInt | typing.SupportsIndex = 0, output_range: typing.SupportsInt | typing.SupportsIndex = 1, invert_output: bool = False) -> None:
            ...
        @property
        def center(self) -> int:
            """
            *< Center value for the input range.
            """
        @center.setter
        def center(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def center_deadband(self) -> int:
            """
            *< Deadband amount around (+-) the center for which output will be 0.
            """
        @center_deadband.setter
        def center_deadband(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def invert_output(self) -> bool:
            """
            *< Whether to invert the output (default False). @note If True will flip the sign of the output after converting from the input distribution.
            """
        @invert_output.setter
        def invert_output(self, arg0: bool) -> None:
            ...
        @property
        def maximum(self) -> int:
            """
            *< Maximum value for the input range.
            """
        @maximum.setter
        def maximum(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def minimum(self) -> int:
            """
            *< Minimum value for the input range.
            """
        @minimum.setter
        def minimum(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def output_center(self) -> int:
            """
            *< The center for the output. Default 0.
            """
        @output_center.setter
        def output_center(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def output_range(self) -> int:
            """
            *< The range (+/-) from the center for the output. Default 1. @note Will be passed through std::abs() to ensure it is positive.
            """
        @output_range.setter
        def output_range(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def range_deadband(self) -> int:
            """
            *< Deadband amount around the minimum and maximum for which output will be min/max output.
            """
        @range_deadband.setter
        def range_deadband(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    def __init__(self) -> None:
        ...
    def get_center_deadband(self) -> int:
        """
        *
           * @brief Return the configured deadband around the center of the input
           *        distribution
           * @return Deadband around the center of the input distribution for this
           *         range mapper.
        """
    def get_maximum(self) -> int:
        """
        *
           * @brief Return the configured maximum of the input distribution
           * @return Maximum of the input distribution for this range mapper.
        """
    def get_minimum(self) -> int:
        """
        *
           * @brief Return the configured minimum of the input distribution
           * @return Minimum of the input distribution for this range mapper.
        """
    def get_output_center(self) -> int:
        """
        *
           * @brief Return the configured center of the output distribution
           * @return Center of the output distribution for this range mapper.
        """
    def get_output_max(self) -> int:
        """
        *
           * @brief Return the configured maximum of the output distribution
           * @return Maximum of the output distribution for this range mapper.
        """
    def get_output_min(self) -> int:
        """
        *
           * @brief Return the configured minimum of the output distribution
           * @return Minimum of the output distribution for this range mapper.
        """
    def get_output_range(self) -> int:
        """
        *
           * @brief Return the configured range of the output distribution
           * @note Always positive.
           * @return Range of the output distribution for this range mapper.
        """
    def get_range(self) -> int:
        """
        *
           * @brief Return the configured range of the input distribution
           * @note Always positive.
           * @return Range of the input distribution for this range mapper.
        """
    def get_range_deadband(self) -> int:
        """
        *
           * @brief Return the configured deadband around the min/max of the input
           *        distribution
           * @return Deadband around the min/max of the input distribution for this
           *         range mapper.
        """
    def map(self, v: typing.SupportsInt | typing.SupportsIndex) -> int:
        """
        *
           * @brief Map a value \\p v from the input distribution into the configured
           *        output range (centered, default [-1,1]).
           * @param v Value from the (possibly uncentered and possibly inverted -
           *        defined by the previously configured Config) input distribution
           * @return Value within the centered output distribution.
        """
    def set_center_deadband(self, deadband: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        *
           * @brief Set the deadband around the center of the input distribution.
           * @param deadband The deadband to use around the center of the input
           *        distribution.
           * @note The deadband must be non-negative.
           * @note The deadband is applied around the center value of the input
           *       distribution.
        """
    def set_range_deadband(self, deadband: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        *
           * @brief Set the deadband around the min/max of the input distribution.
           * @param deadband The deadband to use around the min/max of the input
           *        distribution.
           * @note The deadband must be non-negative.
           * @note The deadband is applied around the min/max values of the input
           *       distribution.
        """
    def unmap(self, v: typing.SupportsInt | typing.SupportsIndex) -> int:
        """
        *
           * @brief Unmap a value \\p v from the configured output range (centered,
           *        default [-1,1]) back into the input distribution.
           * @param v Value from the centered output distribution.
           * @return Value within the input distribution.
        """
class RangeMapper_float:
    """
    *
     * @brief Template class for converting a value from an uncentered [minimum,
     *        maximum] range into a centered output range (default [-1,1]). If
     *        provided a non-zero deadband, it will convert all values within
     *        [center-deadband, center+deadband] to be the configured
     *        output_center (default 0).
     *
     *        The RangeMapper can be optionally configured to invert the input,
     *        so that it will compute the input w.r.t. the configured min/max of
     *        the input range when mapping to the output range - this will mean
     *        that a values within the ranges [minimum, minimum+deadband] and
     *        [maximum-deadband, maximum] will all map to the output_center and
     *        the input center will map to both output_max and output_min
     *        depending on the sign of the input.
     *
     * @tparam T Numeric type to use for the input and output values.
     *
     * @note When inverting the input range, you are introducing a discontinuity
     *       between the input distribution and the output distribution at the
     *       input center. Noise around the input's center value will create
     *       oscillations in the output which will jump between output maximum
     *       and output minimum. Therefore it is advised to use \\p invert_input
     *       sparignly, and to set the values robustly.
     *
     *        The RangeMapper can be optionally configured to invert the output,
     *        so that after converting from the input range to the output range,
     *        it will flip the sign on the output.
     *
     * \\section range_mapper_ex1 Example
     * \\snippet math_example.cpp range_mapper example
    """
    class Config:
        """
        *
           *  @brief Configuration for the input uncentered range with optional
           *  values for the centered output range, default values of 0 output center
           *  and 1 output range provide a default output range between [-1, 1].
        """
        def __init__(self, center: typing.SupportsFloat | typing.SupportsIndex = 0.0, center_deadband: typing.SupportsFloat | typing.SupportsIndex = 0, minimum: typing.SupportsFloat | typing.SupportsIndex = 0.0, maximum: typing.SupportsFloat | typing.SupportsIndex = 0.0, range_deadband: typing.SupportsFloat | typing.SupportsIndex = 0, output_center: typing.SupportsFloat | typing.SupportsIndex = 0, output_range: typing.SupportsFloat | typing.SupportsIndex = 1, invert_output: bool = False) -> None:
            ...
        @property
        def center(self) -> float:
            """
            *< Center value for the input range.
            """
        @center.setter
        def center(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def center_deadband(self) -> float:
            """
            *< Deadband amount around (+-) the center for which output will be 0.
            """
        @center_deadband.setter
        def center_deadband(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def invert_output(self) -> bool:
            """
            *< Whether to invert the output (default False). @note If True will flip the sign of the output after converting from the input distribution.
            """
        @invert_output.setter
        def invert_output(self, arg0: bool) -> None:
            ...
        @property
        def maximum(self) -> float:
            """
            *< Maximum value for the input range.
            """
        @maximum.setter
        def maximum(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def minimum(self) -> float:
            """
            *< Minimum value for the input range.
            """
        @minimum.setter
        def minimum(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_center(self) -> float:
            """
            *< The center for the output. Default 0.
            """
        @output_center.setter
        def output_center(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_range(self) -> float:
            """
            *< The range (+/-) from the center for the output. Default 1. @note Will be passed through std::abs() to ensure it is positive.
            """
        @output_range.setter
        def output_range(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def range_deadband(self) -> float:
            """
            *< Deadband amount around the minimum and maximum for which output will be min/max output.
            """
        @range_deadband.setter
        def range_deadband(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __init__(self) -> None:
        ...
    def get_center_deadband(self) -> float:
        """
        *
           * @brief Return the configured deadband around the center of the input
           *        distribution
           * @return Deadband around the center of the input distribution for this
           *         range mapper.
        """
    def get_maximum(self) -> float:
        """
        *
           * @brief Return the configured maximum of the input distribution
           * @return Maximum of the input distribution for this range mapper.
        """
    def get_minimum(self) -> float:
        """
        *
           * @brief Return the configured minimum of the input distribution
           * @return Minimum of the input distribution for this range mapper.
        """
    def get_output_center(self) -> float:
        """
        *
           * @brief Return the configured center of the output distribution
           * @return Center of the output distribution for this range mapper.
        """
    def get_output_max(self) -> float:
        """
        *
           * @brief Return the configured maximum of the output distribution
           * @return Maximum of the output distribution for this range mapper.
        """
    def get_output_min(self) -> float:
        """
        *
           * @brief Return the configured minimum of the output distribution
           * @return Minimum of the output distribution for this range mapper.
        """
    def get_output_range(self) -> float:
        """
        *
           * @brief Return the configured range of the output distribution
           * @note Always positive.
           * @return Range of the output distribution for this range mapper.
        """
    def get_range(self) -> float:
        """
        *
           * @brief Return the configured range of the input distribution
           * @note Always positive.
           * @return Range of the input distribution for this range mapper.
        """
    def get_range_deadband(self) -> float:
        """
        *
           * @brief Return the configured deadband around the min/max of the input
           *        distribution
           * @return Deadband around the min/max of the input distribution for this
           *         range mapper.
        """
    def map(self, v: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        *
           * @brief Map a value \\p v from the input distribution into the configured
           *        output range (centered, default [-1,1]).
           * @param v Value from the (possibly uncentered and possibly inverted -
           *        defined by the previously configured Config) input distribution
           * @return Value within the centered output distribution.
        """
    def set_center_deadband(self, deadband: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Set the deadband around the center of the input distribution.
           * @param deadband The deadband to use around the center of the input
           *        distribution.
           * @note The deadband must be non-negative.
           * @note The deadband is applied around the center value of the input
           *       distribution.
        """
    def set_range_deadband(self, deadband: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Set the deadband around the min/max of the input distribution.
           * @param deadband The deadband to use around the min/max of the input
           *        distribution.
           * @note The deadband must be non-negative.
           * @note The deadband is applied around the min/max values of the input
           *       distribution.
        """
    def unmap(self, v: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        *
           * @brief Unmap a value \\p v from the configured output range (centered,
           *        default [-1,1]) back into the input distribution.
           * @param v Value from the centered output distribution.
           * @return Value within the input distribution.
        """
class Ndef:
    """
    *
     * @brief implements serialization & deserialization logic for NFC Data
     *        Exchange Format (NDEF) records which can be stored on and
     *        transmitted from NFC devices.
     *
     * @details NDEF records can be composed the following way:
     *   @code{.unparsed}
     *   Bit 7     6       5       4       3       2       1       0
     *   ------  ------  ------  ------  ------  ------  ------  ------
     *   [ MB ]  [ ME ]  [ CF ]  [ SR ]  [ IL ]  [        TNF         ]
     *   [                         TYPE LENGTH  (may be 0)            ]
     *   [                       PAYLOAD LENGTH (1B or 4B, see SR)    ]
     *   [                          ID LENGTH   (if IL)               ]
     *   [                         RECORD TYPE  (if TYPE LENGTH > 0)  ]
     *   [                              ID      (if IL)               ]
     *   [                           PAYLOAD    (payload length bytes)]
     *  @endcode
     *
     *  The first byte (Flags) has these bits:
     *  * Bits 0-3: TNF - Type Name Format - describes record type (see TNF class)
     *  * Bit 3: IL - ID Length - indicates if the ID Length Field is present or not
     *  * Bit 4: SR - Short Record - set to 1 if the payload length field is 1 byte (8
     *      bits / 0-255) or less, otherwise the payload length is 4 bytes
     *  * Bit 5: CF - Chunk Flag - indicates if this is the first record chunk or a
     *      middle record chunk, set to 0 for the first record of the message and
     *      for subsequent records set to 1.
     *  * Bit 6: ME - Message End - 1 indicates if this is the last record in the
     *      message
     *  * Bit 7: MB - Message Begin - 1 indicates if this is the first record in the
     *      message
     *
     * @note Some information about NDEF can be found:
     *       * https://www.maskaravivek.com/post/understanding-the-format-of-ndef-messages/
     *       * https://ndeflib.readthedocs.io/en/stable/records/bluetooth.html
     *       * https://developer.android.com/reference/android/nfc/NdefMessage
     *       * https://www.oreilly.com/library/view/beginning-nfc/9781449324094/ch04.html
     *       * https://learn.adafruit.com/adafruit-pn532-rfid-nfc/ndef
     *
    """
    class TNF:
        """
        *
           * @brief Type Name Format (TNF) field is a 3-bit value that describes the
           *        record type.
           *
           * Some Common TNF::WELL_KNOWN record type strings:
           *   * Text (T)
           *   * URI  (U)
           *   * Smart Poster (Sp)
           *   * Alternative Carrier (ac)
           *   * Handover Carrier (Hc)
           *   * Handover Request (Hr)
           *   * Handover Select (Hs)
        
        
        Members:
        
          empty : /< Record is empty
        
          well_known : /< Type field contains a well-known RTD type name
        
          mime_media : /< Type field contains a media type (RFC 2046)
        
          absolute_uri : /< Type field contains an absolute URI (RFC 3986)
        
          external_type : /< Type field Contains an external type name
        
          unknown : /< Payload type is unknown, type length must be 0.
        
          unchanged : /< Indicates the payload is an intermediate or final chunk of a chunked NDEF record, type length must be 0.
        
          reserved : /< Reserved by the NFC forum for future use
        """
        __members__: typing.ClassVar[dict[str, Ndef.TNF]]
        absolute_uri: typing.ClassVar[Ndef.TNF]
        empty: typing.ClassVar[Ndef.TNF]
        external_type: typing.ClassVar[Ndef.TNF]
        mime_media: typing.ClassVar[Ndef.TNF]
        reserved: typing.ClassVar[Ndef.TNF]
        unchanged: typing.ClassVar[Ndef.TNF]
        unknown: typing.ClassVar[Ndef.TNF]
        well_known: typing.ClassVar[Ndef.TNF]
        @typing.overload
        def __eq__(self, other: Ndef.TNF) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Ndef.TNF) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Ndef.TNF) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Ndef.TNF) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Ndef.TNF) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Ndef.TNF) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class Uic:
        """
        *
           * URI Identifier Codes (UIC), See Table A-3 at
           * https://www.oreilly.com/library/view/beginning-nfc/9781449324094/apa.html
           * and https://learn.adafruit.com/adafruit-pn532-rfid-nfc/ndef
        
        
        Members:
        
          none : /< Exactly as written
        
          http_www : /< http://www.
        
          https_www : /< https://www.
        
          http : /< http://
        
          https : /< https://
        
          tel : /< tel:
        
          mailto : /< mailto:
        
          ftp_anon : /< ftp://anonymous:anonymous@
        
          ftp_ftp : /< ftp://ftp.
        
          ftps : /< ftps://
        
          sftp : /< sftp://
        
          smb : /< smb://
        
          nfs : /< nfs://
        
          ftp : /< ftp://
        
          dav : /< dav://
        
          news : /< news:
        
          telnet : /< telnet://
        
          imap : /< imap:
        
          rstp : /< rtsp://
        
          urn : /< urn:
        
          pop : /< pop:
        
          sip : /< sip:
        
          sips : /< sips:
        
          tftp : /< tftp:
        
          btspp : /< btspp://
        
          btl2_cap : /< btl2cap://
        
          btgoep : /< btgoep://
        
          tcpobex : /< tcpobex://
        
          irdaobex : /< irdaobex://
        
          file : /< file://
        
          urn_epc_id : /< urn:epc:id:
        
          urn_epc_tag : /< urn:epc:tag:
        
          urn_epc_pat : /< urn:epc:pat:
        
          urn_epc_raw : /< urn:epc:raw:
        
          urn_epc : /< urn:epc:
        
          urn_nfc : /< urn:nfc:
        """
        __members__: typing.ClassVar[dict[str, Ndef.Uic]]
        btgoep: typing.ClassVar[Ndef.Uic]
        btl2_cap: typing.ClassVar[Ndef.Uic]
        btspp: typing.ClassVar[Ndef.Uic]
        dav: typing.ClassVar[Ndef.Uic]
        file: typing.ClassVar[Ndef.Uic]
        ftp: typing.ClassVar[Ndef.Uic]
        ftp_anon: typing.ClassVar[Ndef.Uic]
        ftp_ftp: typing.ClassVar[Ndef.Uic]
        ftps: typing.ClassVar[Ndef.Uic]
        http: typing.ClassVar[Ndef.Uic]
        http_www: typing.ClassVar[Ndef.Uic]
        https: typing.ClassVar[Ndef.Uic]
        https_www: typing.ClassVar[Ndef.Uic]
        imap: typing.ClassVar[Ndef.Uic]
        irdaobex: typing.ClassVar[Ndef.Uic]
        mailto: typing.ClassVar[Ndef.Uic]
        news: typing.ClassVar[Ndef.Uic]
        nfs: typing.ClassVar[Ndef.Uic]
        none: typing.ClassVar[Ndef.Uic]
        pop: typing.ClassVar[Ndef.Uic]
        rstp: typing.ClassVar[Ndef.Uic]
        sftp: typing.ClassVar[Ndef.Uic]
        sip: typing.ClassVar[Ndef.Uic]
        sips: typing.ClassVar[Ndef.Uic]
        smb: typing.ClassVar[Ndef.Uic]
        tcpobex: typing.ClassVar[Ndef.Uic]
        tel: typing.ClassVar[Ndef.Uic]
        telnet: typing.ClassVar[Ndef.Uic]
        tftp: typing.ClassVar[Ndef.Uic]
        urn: typing.ClassVar[Ndef.Uic]
        urn_epc: typing.ClassVar[Ndef.Uic]
        urn_epc_id: typing.ClassVar[Ndef.Uic]
        urn_epc_pat: typing.ClassVar[Ndef.Uic]
        urn_epc_raw: typing.ClassVar[Ndef.Uic]
        urn_epc_tag: typing.ClassVar[Ndef.Uic]
        urn_nfc: typing.ClassVar[Ndef.Uic]
        @typing.overload
        def __eq__(self, other: Ndef.Uic) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Ndef.Uic) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Ndef.Uic) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Ndef.Uic) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Ndef.Uic) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Ndef.Uic) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class BtType:
        """
        *
           * @brief Type of Bluetooth radios.
        
        
        Members:
        
          bredr : /< BT Classic
        
          ble : /< BT Low Energy
        """
        __members__: typing.ClassVar[dict[str, Ndef.BtType]]
        ble: typing.ClassVar[Ndef.BtType]
        bredr: typing.ClassVar[Ndef.BtType]
        @typing.overload
        def __eq__(self, other: Ndef.BtType) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Ndef.BtType) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Ndef.BtType) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Ndef.BtType) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Ndef.BtType) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Ndef.BtType) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class BtAppearance:
        """
        *
           * @brief Some appearance codes for BLE radios.
        
        
        Members:
        
          unknown : /< Generic Unknown
        
          phone : /< Generic Phone
        
          computer : /< Generic Computer
        
          watch : /< Generic Watch
        
          clock : /< Generic Clock
        
          display : /< Generic Display
        
          remote_control : /< Generic Remote Control
        
          generic_hid : /< Generic HID
        
          keyboard : /< HID Keyboard
        
          mouse : /< HID Mouse
        
          joystick : /< HID Joystick
        
          gamepad : /< HID Gamepad
        
          touchpad : /< HID Touchpad
        
          gaming : /< Generic Gaming group
        """
        __members__: typing.ClassVar[dict[str, Ndef.BtAppearance]]
        clock: typing.ClassVar[Ndef.BtAppearance]
        computer: typing.ClassVar[Ndef.BtAppearance]
        display: typing.ClassVar[Ndef.BtAppearance]
        gamepad: typing.ClassVar[Ndef.BtAppearance]
        gaming: typing.ClassVar[Ndef.BtAppearance]
        generic_hid: typing.ClassVar[Ndef.BtAppearance]
        joystick: typing.ClassVar[Ndef.BtAppearance]
        keyboard: typing.ClassVar[Ndef.BtAppearance]
        mouse: typing.ClassVar[Ndef.BtAppearance]
        phone: typing.ClassVar[Ndef.BtAppearance]
        remote_control: typing.ClassVar[Ndef.BtAppearance]
        touchpad: typing.ClassVar[Ndef.BtAppearance]
        unknown: typing.ClassVar[Ndef.BtAppearance]
        watch: typing.ClassVar[Ndef.BtAppearance]
        @typing.overload
        def __eq__(self, other: Ndef.BtAppearance) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Ndef.BtAppearance) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Ndef.BtAppearance) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Ndef.BtAppearance) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Ndef.BtAppearance) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Ndef.BtAppearance) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class CarrierPowerState:
        """
        *
           * @brief Power state of a BLE radio.
           * @details Representation of the carrier power state in a Handover Select
           *          message.
        
        
        Members:
        
          inactive : /< Carrier power is off
        
          active : /< Carrier power is on
        
          activating : /< Carrier power is turning on
        
          unknown : /< Carrier power state is unknown
        """
        __members__: typing.ClassVar[dict[str, Ndef.CarrierPowerState]]
        activating: typing.ClassVar[Ndef.CarrierPowerState]
        active: typing.ClassVar[Ndef.CarrierPowerState]
        inactive: typing.ClassVar[Ndef.CarrierPowerState]
        unknown: typing.ClassVar[Ndef.CarrierPowerState]
        @typing.overload
        def __eq__(self, other: Ndef.CarrierPowerState) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Ndef.CarrierPowerState) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Ndef.CarrierPowerState) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Ndef.CarrierPowerState) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Ndef.CarrierPowerState) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Ndef.CarrierPowerState) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class BtEir:
        """
        *
           * @brief Extended Inquiry Response (EIR) codes for data types in BT and BLE
           *        out of band (OOB) pairing NDEF records.
        
        
        Members:
        
          flags : /< BT flags: b0: LE limited discoverable mode, b1: LE general discoverable mode, b2: BR/EDR not supported, b3: Simultaneous LE & BR/EDR controller, b4: simultaneous LE & BR/EDR Host
        
          uuids_16_bit_partial : /< Incomplete list of 16 bit service class UUIDs
        
          uuids_16_bit_complete : /< Complete list of 16 bit service class UUIDs
        
          uuids_32_bit_partial : /< Incomplete list of 32 bit service class UUIDs
        
          uuids_32_bit_complete : /< Complete list of 32 bit service class UUIDs
        
          uuids_128_bit_partial : /< Incomplete list of 128 bit service class UUIDs
        
          uuids_128_bit_complete : /< Complete list of 128 bit service class UUIDs
        
          short_local_name : /< Shortened Bluetooth Local Name
        
          long_local_name : /< Complete Bluetooth Local Name
        
          tx_power_level : /< TX Power level (1 byte), -127 dBm to +127 dBm
        
          class_of_device : /< Class of Device
        
          sp_hash_c192 : /< Simple Pairing Hash C-192
        
          sp_random_r192 : /< Simple Pairing Randomizer R-192
        
          security_manager_tk : /< Security Manager TK Value (LE Legacy Pairing)
        
          security_manager_flags : /< Flags (1 B), b0: OOB flags field (1 = 00B data present, 0 not), b1: LE Supported (host), b2: Simultaneous LE & BR/EDR to same device capable (host), b3: address type (0 = public, 1 = random)
        
          appearance : /< Appearance
        
          mac : /< Bluetooth Device Address
        
          le_role : /< LE Role
        
          sp_hash_c256 : /< Simple Pairing Hash C-256
        
          sp_hash_r256 : /< Simple Pairing Randomizer R-256
        
          le_sc_confirmation : /< LE Secure Connections Confirmation Value
        
          le_sc_random : /< LE Secure Connections Random Value
        """
        __members__: typing.ClassVar[dict[str, Ndef.BtEir]]
        appearance: typing.ClassVar[Ndef.BtEir]
        class_of_device: typing.ClassVar[Ndef.BtEir]
        flags: typing.ClassVar[Ndef.BtEir]
        le_role: typing.ClassVar[Ndef.BtEir]
        le_sc_confirmation: typing.ClassVar[Ndef.BtEir]
        le_sc_random: typing.ClassVar[Ndef.BtEir]
        long_local_name: typing.ClassVar[Ndef.BtEir]
        mac: typing.ClassVar[Ndef.BtEir]
        security_manager_flags: typing.ClassVar[Ndef.BtEir]
        security_manager_tk: typing.ClassVar[Ndef.BtEir]
        short_local_name: typing.ClassVar[Ndef.BtEir]
        sp_hash_c192: typing.ClassVar[Ndef.BtEir]
        sp_hash_c256: typing.ClassVar[Ndef.BtEir]
        sp_hash_r256: typing.ClassVar[Ndef.BtEir]
        sp_random_r192: typing.ClassVar[Ndef.BtEir]
        tx_power_level: typing.ClassVar[Ndef.BtEir]
        uuids_128_bit_complete: typing.ClassVar[Ndef.BtEir]
        uuids_128_bit_partial: typing.ClassVar[Ndef.BtEir]
        uuids_16_bit_complete: typing.ClassVar[Ndef.BtEir]
        uuids_16_bit_partial: typing.ClassVar[Ndef.BtEir]
        uuids_32_bit_complete: typing.ClassVar[Ndef.BtEir]
        uuids_32_bit_partial: typing.ClassVar[Ndef.BtEir]
        @typing.overload
        def __eq__(self, other: Ndef.BtEir) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Ndef.BtEir) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Ndef.BtEir) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Ndef.BtEir) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Ndef.BtEir) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Ndef.BtEir) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class BleRole:
        """
        *
           * @brief Possible roles for BLE records to indicate support for.
        
        
        Members:
        
          peripheral_only : /< Radio can only act as a peripheral
        
          central_only : /< Radio can only act as a central
        
          peripheral_central : /< Radio can act as both a peripheral and a central, but prefers peripheral
        
          central_peripheral : /< Radio can act as both a peripheral and a central, but prefers central
        """
        __members__: typing.ClassVar[dict[str, Ndef.BleRole]]
        central_only: typing.ClassVar[Ndef.BleRole]
        central_peripheral: typing.ClassVar[Ndef.BleRole]
        peripheral_central: typing.ClassVar[Ndef.BleRole]
        peripheral_only: typing.ClassVar[Ndef.BleRole]
        @typing.overload
        def __eq__(self, other: Ndef.BleRole) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Ndef.BleRole) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Ndef.BleRole) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Ndef.BleRole) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Ndef.BleRole) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Ndef.BleRole) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class WifiEncryptionType:
        """
        *
           * @brief Types of configurable encryption for WiFi networks
        
        
        Members:
        
          none : /< No encryption
        
          wep : /< WEP
        
          tkip : /< TKIP
        
          aes : /< AES
        """
        __members__: typing.ClassVar[dict[str, Ndef.WifiEncryptionType]]
        aes: typing.ClassVar[Ndef.WifiEncryptionType]
        none: typing.ClassVar[Ndef.WifiEncryptionType]
        tkip: typing.ClassVar[Ndef.WifiEncryptionType]
        wep: typing.ClassVar[Ndef.WifiEncryptionType]
        @typing.overload
        def __eq__(self, other: Ndef.WifiEncryptionType) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Ndef.WifiEncryptionType) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Ndef.WifiEncryptionType) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Ndef.WifiEncryptionType) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Ndef.WifiEncryptionType) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Ndef.WifiEncryptionType) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class WifiAuthenticationType:
        """
        *
           * @brief WiFi network authentication
        
        
        Members:
        
          open : /< Open / no security
        
          wpa_personal : /< WPA personal
        
          shared : /< Shared key
        
          wpa_enterprise : /< WPA enterprise
        
          wpa2_enterprise : /< WPA2 Enterprise
        
          wpa2_personal : /< WPA2 personal
        
          wpa_wpa2_personal : /< Both WPA and WPA2 personal
        """
        __members__: typing.ClassVar[dict[str, Ndef.WifiAuthenticationType]]
        open: typing.ClassVar[Ndef.WifiAuthenticationType]
        shared: typing.ClassVar[Ndef.WifiAuthenticationType]
        wpa2_enterprise: typing.ClassVar[Ndef.WifiAuthenticationType]
        wpa2_personal: typing.ClassVar[Ndef.WifiAuthenticationType]
        wpa_enterprise: typing.ClassVar[Ndef.WifiAuthenticationType]
        wpa_personal: typing.ClassVar[Ndef.WifiAuthenticationType]
        wpa_wpa2_personal: typing.ClassVar[Ndef.WifiAuthenticationType]
        @typing.overload
        def __eq__(self, other: Ndef.WifiAuthenticationType) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Ndef.WifiAuthenticationType) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Ndef.WifiAuthenticationType) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Ndef.WifiAuthenticationType) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Ndef.WifiAuthenticationType) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Ndef.WifiAuthenticationType) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class WifiConfig:
        """
        *
           * @brief Configuration structure for wifi configuration ndef structure.
        """
        def __init__(self, ssid: str = '', key: str = '', authentication: Ndef.WifiAuthenticationType = Ndef.WifiAuthenticationType.wpa2_personal, encryption: Ndef.WifiEncryptionType = Ndef.WifiEncryptionType.aes, mac_address: typing.SupportsInt | typing.SupportsIndex = 281474976710655) -> None:
            ...
        @property
        def authentication(self) -> Ndef.WifiAuthenticationType:
            """
            /< Authentication type the network uses.
            """
        @authentication.setter
        def authentication(self, arg0: Ndef.WifiAuthenticationType) -> None:
            ...
        @property
        def encryption(self) -> Ndef.WifiEncryptionType:
            """
            /< Encryption type the network uses.
            """
        @encryption.setter
        def encryption(self, arg0: Ndef.WifiEncryptionType) -> None:
            ...
        @property
        def key(self) -> str:
            """
            /< Security key / password for the network
            """
        @key.setter
        def key(self, arg0: str) -> None:
            ...
        @property
        def mac_address(self) -> int:
            """
            /< Broadcast MAC address FF:FF:FF:FF:FF:FF
            """
        @mac_address.setter
        def mac_address(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def ssid(self) -> str:
            """
            /< SSID for the network
            """
        @ssid.setter
        def ssid(self, arg0: str) -> None:
            ...
    handover_version: typing.ClassVar[int] = 19
    """
    /< Connection Handover version 1.3
    """
    @staticmethod
    def make_alternative_carrier(power_state: Ndef.CarrierPowerState, carrier_data_ref: typing.SupportsInt | typing.SupportsIndex) -> Ndef:
        """
        *
           * @brief Create a Handover Request record for a Bluetooth device.
           * @details See page 18 of https://core.ac.uk/download/pdf/250136576.pdf for more details.
           * @param power_state Power state of the alternative carrier.
           * @param carrier_data_ref Reference to the carrier data record, which is the
           *        record that contains the actual bluetooth data. This should be the
           *        same as the id of the carrier data record, such as '0'.
           * @return NDEF record object.
        """
    @staticmethod
    def make_android_launcher(uri: str) -> Ndef:
        """
        *
           * @brief Static function to make an NDEF record for launching an Android App.
           * @param uri URI for the android package / app to launch.
           * @return NDEF record object.
        """
    @staticmethod
    def make_collision_resolution_record(random_number: typing.SupportsInt | typing.SupportsIndex) -> Ndef:
        """
           * @brief Create a collision resolution record.
           * @param random_number Random number to use for the collision resolution.
           * @return NDEF record object.
        """
    @staticmethod
    def make_handover_request(carrier_data_ref: typing.SupportsInt | typing.SupportsIndex) -> Ndef:
        """
        *
           * @brief Create a Handover request record for a Bluetooth device.
           * @see
           * https://members.nfc-forum.org/apps/group_public/download.php/18688/NFCForum-AD-BTSSP_1_1.pdf
           * @param carrier_data_ref Reference to the carrier data record, which is the
           *        record that contains the actual bluetooth data. This should be the
           *        same as the id of the carrier data record, such as '0'.
           * @return NDEF record object.
        """
    @staticmethod
    def make_handover_select(carrier_data_ref: typing.SupportsInt | typing.SupportsIndex) -> Ndef:
        """
        *
           * @brief Create a Handover Select record for a Bluetooth device.
           * @see
           * https://members.nfc-forum.org/apps/group_public/download.php/18688/NFCForum-AD-BTSSP_1_1.pdf
           * @param carrier_data_ref Reference to the carrier data record, which is the
           *        record that contains the actual bluetooth data. This should be the
           *        same as the id of the carrier data record, such as '0'.
           * @return NDEF record object.
        """
    @staticmethod
    def make_le_oob_pairing(mac_addr: typing.SupportsInt | typing.SupportsIndex, role: Ndef.BleRole, name: str = '', appearance: Ndef.BtAppearance = Ndef.BtAppearance.unknown, random_value: str = '', confirm_value: str = '', tk: str = '') -> Ndef:
        """
        *
           * @brief Static function to make an NDEF record for BLE OOB Pairing (Android).
           * @param mac_addr 48 bit MAC Address of the BLE radio.
           * @note If the address is e.g. f4:12:fa:42:fe:9e then the mac_addr should be
           *       0xf412fa42fe9e.
           * @param role The BLE role of the device (central / peripheral / dual)
           * @param name Name of the BLE device. Optional.
           * @param appearance BtAppearance of the device. Optional.
           * @param random_value The Simple pairing randomizer R for the pairing. (16 bytes, optional)
           * @param confirm_value The Simple pairing hash C (confirm value) for the pairing. (16 bytes,
           * optional)
           * @param tk Temporary key for the pairing (16 bytes, optional)
           * @return NDEF record object.
        """
    @staticmethod
    def make_oob_pairing(mac_addr: typing.SupportsInt | typing.SupportsIndex, device_class: typing.SupportsInt | typing.SupportsIndex, name: str, random_value: str = '', confirm_value: str = '') -> Ndef:
        """
        *
           * @brief Static function to make an NDEF record for BT classic OOB Pairing (Android).
           * @param mac_addr 48 bit MAC Address of the BT radio
           * @note If the address is e.g. f4:12:fa:42:fe:9e then the mac_addr should be
           *       0xf412fa42fe9e.
           * @param device_class The bluetooth device class for this radio.
           * @param name Name of the BT device.
           * @param random_value The Simple pairing randomizer R for the pairing.
           * @param confirm_value The Simple pairing hash C (confirm value) for the
           *                      pairing.
           * @return NDEF record object.
        """
    @staticmethod
    def make_text(text: str) -> Ndef:
        """
        *
           * @brief Static function to make an NDEF record for transmitting english
           *        text.
           * @param text The text that the NDEF record will hold.
           * @return NDEF record object.
        """
    @staticmethod
    def make_uri(uri: str, uic: Ndef.Uic = Ndef.Uic.none) -> Ndef:
        """
        *
           * @brief Static function to make an NDEF record for loading a URI.
           * @param uri URI for the record to point to.
           * @param uic UIC for the uri - helps shorten the uri text / NDEF record.
           * @return NDEF record object.
        """
    @staticmethod
    def make_wifi_config(config: Ndef.WifiConfig) -> Ndef:
        """
        *
           * @brief Create a WiFi credential tag.
           * @param config WifiConfig describing the WiFi network.
           * @return NDEF record object.
        """
    def __init__(self, tnf: Ndef.TNF, type: str, payload: str) -> None:
        """
        *
           * @brief Makes an NDEF record with header and payload.
           * @param tnf The TNF for this packet.
           * @param type String view for the type of this packet
           * @param payload The payload data for the packet
        """
    def get_id(self) -> int:
        """
        *
           * @brief Get the ID of the NDEF record.
           * @return ID of the NDEF record.
        """
    def get_size(self) -> int:
        """
        *
           * @brief Get the number of bytes needed for the NDEF record.
           * @return Size of the NDEF record (bytes), for serialization.
        """
    def payload(self) -> list[int]:
        """
        *
           * @brief Return just the payload as a vector of bytes.
           * @return Payload of the NDEF record as a vector of bytes.
        """
    def serialize(self, message_begin: bool = True, message_end: bool = True) -> list[int]:
        """
        *
           * @brief Serialize the NDEF record into a sequence of bytes.
           * @param message_begin True if this is the first record in the message.
           * @param message_end True if this is the last record in the message.
           * @return The vector<uint8_t> of bytes representing the NDEF record.
        """
    def set_id(self, id: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        *
           * @brief Set the payload ID of the NDEF record.
           * @param id ID of the NDEF record.
        """
class Pid:
    """
    *
     *  @brief Simple PID (proportional, integral, derivative) controller class
     *         with integrator clamping, output clamping, and prevention of
     *         integrator windup during output saturation. This class is
     *         thread-safe, so you can update(), clear(), and change_gains() from
     *         multiple threads if needed.
     *
     * \\section pid_ex1 Basic PID Example
     * \\snippet pid_example.cpp pid example
     * \\section pid_ex2 Complex PID Example
     * \\snippet pid_example.cpp complex pid example
    """
    class Config:
        """
        """
        def __init__(self, kp: typing.SupportsFloat | typing.SupportsIndex = 0.0, ki: typing.SupportsFloat | typing.SupportsIndex = 0.0, kd: typing.SupportsFloat | typing.SupportsIndex = 0.0, integrator_min: typing.SupportsFloat | typing.SupportsIndex = 0.0, integrator_max: typing.SupportsFloat | typing.SupportsIndex = 0.0, output_min: typing.SupportsFloat | typing.SupportsIndex = 0.0, output_max: typing.SupportsFloat | typing.SupportsIndex = 0.0, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def integrator_max(self) -> float:
            """
            *< Maximum value the integrator can wind up to. @note Operates at the same scale as \\p output_min and \\p output_max.
            """
        @integrator_max.setter
        def integrator_max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def integrator_min(self) -> float:
            """
            *< Minimum value the integrator can wind down to. @note Operates at the same scale as \\p output_min and \\p output_max. Could be 0 or negative. Can have different magnitude from integrator_max for asymmetric response.
            """
        @integrator_min.setter
        def integrator_min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def kd(self) -> float:
            """
            *< Derivative gain. @note should not be pre-divided by the time-constant.
            """
        @kd.setter
        def kd(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def ki(self) -> float:
            """
            *< Integral gain. @note should not be pre-multiplied by the time constant.
            """
        @ki.setter
        def ki(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def kp(self) -> float:
            """
            *< Proportional gain.
            """
        @kp.setter
        def kp(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            *< Verbosity for the adc logger.
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def output_max(self) -> float:
            """
            *< Limit the maximum output value.
            """
        @output_max.setter
        def output_max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_min(self) -> float:
            """
            *< Limit the minimum output value. Can be a different magnitude from output max for asymmetric output behavior.
            """
        @output_min.setter
        def output_min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __call__(self, error: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        *
           * @brief Update the PID controller with the latest error measurement,
           *        getting the output control signal in return.
           *
           * @note Tracks invocation timing to better compute time-accurate
           *       integral/derivative signals.
           *
           * @param error Latest error signal.
           * @return The output control signal based on the PID state and error.
        """
    def __init__(self, arg0: Pid.Config) -> None:
        ...
    def get_config(self) -> Pid.Config:
        """
        *
           * @brief Get the configuration for the PID (gains, etc.).
           * @return Config structure containing gains, etc.
        """
    def get_error(self) -> float:
        """
        *
           * @brief Get the current error (as of the last time update() or operator()
           *        were called)
           * @return Most recent error.
        """
    def get_integrator(self) -> float:
        """
        *
           * @brief Get the current integrator (as of the last time update() or
           *        operator() were called)
           * @return Most recent integrator value.
        """
    @typing.overload
    def update(self, error: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        Update the PID controller with the latest error measurement, timing the integral and derivative with the clock since the previous call.
        """
    @typing.overload
    def update(self, error: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        *
           * @brief Update the PID controller with the latest error measurement and
           *        the time since the previous update, getting the output control
           *        signal in return.
           *
           * Uses \\p dt instead of the clock, so a caller that owns the timing (a
           * fixed-rate control loop, a simulation, a test) gets a deterministic
           * result. Do not mix it with update(float) on one controller: that one
           * measures the time since its own previous call.
           *
           * @param error Latest error signal.
           * @param dt Time since the previous update, in seconds (0 on the first
           *        update: no integral or derivative contribution).
           * @return The output control signal based on the PID state and error.
        """
class QosBand:
    """
    *
     * @brief Bucketed priority band ("quality of service" class) for schedulable
     *        work such as espp::ThreadPool jobs and espp::SocketReactor
     *        registrations.
     *
     * Bands are deliberately coarse (four fixed buckets, Linux-scheduler style
     * "bands" rather than fine-grained priorities): lower numeric value = more
     * urgent. QosBand::Normal is the default everywhere and preserves the
     * pre-band, single-FIFO-queue behavior when no other band is used.
    
    
    Members:
    
      critical : /< Most urgent. Serviced before all other bands.
    
      high : /< Urgent, but yields to Critical.
    
      normal : /< Default band; matches the pre-band FIFO behavior.
    
      low : /< Background / bulk work; serviced only when the more urgent bands are empty (subject to aging, see espp::ThreadPool).
    """
    __members__: typing.ClassVar[dict[str, QosBand]]
    critical: typing.ClassVar[QosBand]
    high: typing.ClassVar[QosBand]
    low: typing.ClassVar[QosBand]
    normal: typing.ClassVar[QosBand]
    @typing.overload
    def __eq__(self, other: QosBand) -> bool:
        ...
    @typing.overload
    def __eq__(self, other: typing.Any) -> bool:
        ...
    @typing.overload
    def __ge__(self, other: QosBand) -> bool:
        ...
    @typing.overload
    def __ge__(self, other: typing.Any) -> None:
        ...
    def __getstate__(self) -> int:
        ...
    @typing.overload
    def __gt__(self, other: QosBand) -> bool:
        ...
    @typing.overload
    def __gt__(self, other: typing.Any) -> None:
        ...
    def __hash__(self) -> int:
        ...
    def __index__(self) -> int:
        ...
    def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __int__(self) -> int:
        ...
    @typing.overload
    def __le__(self, other: QosBand) -> bool:
        ...
    @typing.overload
    def __le__(self, other: typing.Any) -> None:
        ...
    @typing.overload
    def __lt__(self, other: QosBand) -> bool:
        ...
    @typing.overload
    def __lt__(self, other: typing.Any) -> None:
        ...
    @typing.overload
    def __ne__(self, other: QosBand) -> bool:
        ...
    @typing.overload
    def __ne__(self, other: typing.Any) -> bool:
        ...
    def __repr__(self) -> str:
        ...
    def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __str__(self) -> str:
        ...
    @property
    def name(self) -> str:
        ...
    @property
    def value(self) -> int:
        ...
class Task:
    """
    *
     * @brief Task provides an abstraction over std::thread which optionally
     * includes memory / priority configuration on ESP systems. It allows users to
     * easily stop the task, and will automatically stop itself if destroyed.
     *
     * There is also a utility function which can be used to get the info for the
     * task of the current context, or for a provided Task object.
     *
     * There is also a helper function to run a lambda on a specific core, which can
     * be used to run a specific function on a specific core, as you might want to
     * do when registering an interrupt driver on a specific core.
     *
     * \\section task_ex1 Basic Task Example
     * \\snippet task_example.cpp Task example
     * \\section task_ex2 Task Watchdog Example
     * \\snippet task_example.cpp task watchdog example
     * \\section task_ex3 Many Task Example
     * \\snippet task_example.cpp ManyTask example
     * \\section task_ex4 Long Running Task Example
     * \\snippet task_example.cpp LongRunningTask example
     * \\section task_ex5 Long Running Task Notified Example (Recommended)
     * \\snippet task_example.cpp LongRunningTaskNotified example
     * \\section task_ex6 Task Info Example
     * \\snippet task_example.cpp Task Info example
     * \\section task_ex7 Task Request Stop Example
     * \\snippet task_example.cpp Task Request Stop example
     * \\section task_ex8 Task Priority and Core Affinity Example
     * \\snippet task_example.cpp Task Priority and Core example
     *
     * \\section run_on_core_ex1 Run on Core Example
     * \\snippet task_example.cpp run on core example
     * \\section run_on_core_ex2 Run on Core (Non-Blocking) Example
     * \\snippet task_example.cpp run on core nonblocking example
    """
    class BaseConfig:
        """
        *
           * @brief Base configuration struct for the Task.
           * @note This is designed to be used as a configuration struct in other classes
           *       that may have a Task as a member.
        """
        def __init__(self, name: str = '', stack_size_bytes: typing.SupportsInt | typing.SupportsIndex = 4096, priority: typing.SupportsInt | typing.SupportsIndex = 0, core_id: typing.SupportsInt | typing.SupportsIndex = -1, stack_alloc_caps: typing.SupportsInt | typing.SupportsIndex = 0, host_realtime: bool = False) -> None:
            ...
        @property
        def core_id(self) -> int:
            """
            *< Core ID of the task, -1 means it is not pinned to any core.
            """
        @core_id.setter
        def core_id(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def host_realtime(self) -> bool:
            """
            *< Opt-in to applying the priority to the OS thread on HOST platforms (ignored on ESP, where the FreeRTOS priority is always applied). When False (the default) the thread uses the OS default scheduling, matching espp's historical host behavior. When True: on Linux and macOS, priority 0 resets the thread to the default scheduler (SCHED_OTHER) while priority >= 1 is mapped linearly onto the SCHED_FIFO real-time priority range - giving True preemptive priority scheduling when permitted; on Windows the priority is mapped best-effort onto SetThreadPriority() classes (NORMAL / ABOVE_NORMAL / HIGHEST / TIME_CRITICAL). @warning A SCHED_FIFO thread that spins can starve the rest of the system. On Linux this requires CAP_SYS_NICE or an RLIMIT_RTPRIO allowance (and delivers hard preemption on PREEMPT_RT kernels); without permission the task falls back gracefully to default scheduling with a one-time warning.
            """
        @host_realtime.setter
        def host_realtime(self, arg0: bool) -> None:
            ...
        @property
        def name(self) -> str:
            """
            *< Name of the task
            """
        @name.setter
        def name(self, arg0: str) -> None:
            ...
        @property
        def priority(self) -> int:
            """
            *< Priority of the task; 0 is the lowest, and espp uses the FreeRTOS convention that ~25 is the highest useful "real-time" priority. Platform semantics: on ESP this is the FreeRTOS task priority (clamped to configMAX_PRIORITIES - 1) and is always applied. On host platforms (Linux / macOS / Windows) the priority is stored but only applied to the OS thread when host_realtime is set - see below.
            """
        @priority.setter
        def priority(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def stack_alloc_caps(self) -> int:
            """
            *< ESP only (ignored on host platforms, like core_id): heap capabilities (MALLOC_CAP_*) the task's stack is allocated with; 0 (the default) keeps the pthread default allocation caps (esp_pthread_get_default_config()). Set `MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT` to put the stack in PSRAM on targets where internal RAM is the scarce resource (ESP32-S3 / -P4); that needs CONFIG_SPIRAM_ALLOW_STACK_EXTERNAL_MEMORY (and the task must not run code that requires an internal-RAM stack, such as flash writes with the cache disabled).
            """
        @stack_alloc_caps.setter
        def stack_alloc_caps(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def stack_size_bytes(self) -> int:
            """
            *< Stack Size (B) allocated to the task.
            """
        @stack_size_bytes.setter
        def stack_size_bytes(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    class Config:
        """
        *
           * @brief Configuration struct for the Task.
           *        Can be initialized with any of the supported callback function
           *        signatures.
        """
        def __init__(self, callback: collections.abc.Callable[[typing.Any, typing.Any, bool], bool] | collections.abc.Callable[[typing.Any, typing.Any], bool] | collections.abc.Callable[[], bool] | None = None, task_config: Task.BaseConfig = ..., log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def callback(self) -> collections.abc.Callable[[typing.Any, typing.Any, bool], bool] | collections.abc.Callable[[typing.Any, typing.Any], bool] | collections.abc.Callable[[], bool] | None:
            """
            *< Callback function
            """
        @callback.setter
        def callback(self, arg0: collections.abc.Callable[[typing.Any, typing.Any, bool], bool] | collections.abc.Callable[[typing.Any, typing.Any], bool] | collections.abc.Callable[[], bool] | None) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            *< Log verbosity for the task.
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def task_config(self) -> Task.BaseConfig:
            """
            *< Base configuration for the task.
            """
        @task_config.setter
        def task_config(self, arg0: Task.BaseConfig) -> None:
            ...
    @staticmethod
    def get_current_id() -> typing.Any:
        """
        *
           * @brief Get the ID for the current thread / task context.
           * @return ID for the current thread / task context.
        """
    @typing.overload
    def __init__(self, arg0: collections.abc.Callable[[], bool], arg1: Task.BaseConfig) -> None:
        ...
    @typing.overload
    def __init__(self, arg0: collections.abc.Callable[[], bool], arg1: Task.BaseConfig, arg2: Logger.Verbosity) -> None:
        ...
    def get_configured_priority(self) -> int:
        """
        *
           * @brief Get the priority stored in the task's configuration.
           * @details This is the value set at construction or via set_priority(); it
           *          is the priority the task will be started with (and, if the task
           *          is running, the priority that was last requested for it).
           * @return The configured priority (0 is lowest; see BaseConfig::priority).
        """
    def get_id(self) -> typing.Any:
        """
        *
           * @brief Get the ID for this Task's thread / task context.
           * @return ID for this Task's thread / task context.
           * @warning This will only return a valid id if the task is started.
        """
    def is_running(self) -> bool:
        """
        *
           * @brief Is the task running?
           *
           * @return True if the task is running, False otherwise.
        """
    def is_started(self) -> bool:
        """
        *
           * @brief Has the task been started or not?
           *
           * @return True if the task is started / running, False otherwise.
        """
    def set_core_id(self, core_id: typing.SupportsInt | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Set the core affinity (core ID) of the task.
           * @details The new core ID is always stored in the task's configuration, so
           *          it will be used the next time the task is started. On the default
           *          ESP-IDF FreeRTOS port a running task's core affinity cannot be
           *          changed (it is fixed when the task is created), so for an
           *          already-started task this only takes effect after a stop()/start().
           *          If the underlying FreeRTOS build does provide a runtime
           *          core-affinity API (configUSE_CORE_AFFINITY on a multi-core SMP
           *          build), the change is applied to the live task immediately.
           * @param core_id Core to pin the task to (0 or 1), or -1 to leave the task
           *          unpinned (able to run on any core).
           * @return True if the change was applied to the currently-running task; False
           *          if the task is not running or the platform cannot change a live
           *          task's core affinity (in which case the new value still takes
           *          effect the next time the task is started).
        """
    def set_priority(self, priority: typing.SupportsInt | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Set the priority of the task.
           * @details The new priority is always stored in the task's configuration, so
           *          it will be used the next time the task is started. If the task is
           *          currently running, the change is also applied to the live task
           *          immediately: via vTaskPrioritySet() on ESP, via
           *          pthread_setschedparam() (SCHED_FIFO for priority >= 1, default
           *          scheduling for priority 0) on Linux/macOS, and via
           *          SetThreadPriority() on Windows. See BaseConfig::priority for the
           *          per-platform semantics (including the unprivileged-Linux graceful
           *          fallback).
           * @param priority New priority (0 is lowest; see BaseConfig::priority). It is
           *          clamped to [0, configMAX_PRIORITIES - 1] on ESP.
           * @return True if the change was applied to the currently-running task; False
           *          if the task is not running (the new value still takes effect the
           *          next time the task is started) or the platform / privileges did
           *          not allow changing the live task's scheduling.
        """
    def start(self) -> bool:
        """
        *
           * @brief Start executing the task.
           *
           * @return True if the task started, False if it was already started.
        """
    def stop(self) -> bool:
        """
        *
           * @brief Stop the task execution.
           * @details This will request the task to stop, notify the condition variable,
           *          and (if this calling context is not the task context) join the
           *          thread.
           * @return True if the task stopped, False if it was not started / already
           *         stopped.
        """
class Dscp:
    """
    / @brief Standard DiffServ code points (DSCP) for IP traffic marking.
    /
    / A DSCP is the 6-bit field carried in the upper bits of the IP TOS /
    / Traffic Class byte (RFC 2474); network devices use it to prioritize,
    / queue, or drop traffic. The named values below are the IANA-registered
    / per-hop behaviors, so application code can write `Dscp::Ef` instead of a
    / magic number:
    /
    / - **CS0..CS7** - class selectors (RFC 2474): backwards-compatible with the
    /   legacy IP precedence bits. CS0 (0) is default/best-effort forwarding;
    /   higher classes are conventionally more important (CS6/CS7 are typically
    /   reserved for network control traffic).
    / - **AF11..AF43** - assured forwarding (RFC 2597): four classes (AF1x
    /   lowest priority .. AF4x highest), each with three drop precedences
    /   (x1 = lowest drop probability .. x3 = highest). E.g. AF41 = high
    /   priority, low drop probability.
    / - **EF** - expedited forwarding (RFC 3246): the standard marking for
    /   low-latency, low-jitter traffic (e.g. voice / control loops).
    / - **VoiceAdmit** - capacity-admitted EF traffic (RFC 5865).
    / - **LE** - lower effort (RFC 8622): scavenger-class traffic that should
    /   yield to everything else (e.g. bulk background transfers).
    /
    / Enumerator names are CamelCase (Ef, Cs5, Af41) rather than the all-caps
    / RFC names (EF, CS5, AF41) because platform headers define macros with the
    / all-caps names (e.g. newlib's <sys/termios.h> defines CS5/CS6/CS7), which
    / would break the enum wherever both headers are included.
    /
    / A custom (non-standard) code point can still be expressed with
    / `static_cast<Dscp>(value)` for values 0-63; consumers reject out-of-range
    / values.
    
    Members:
    
      cs0 : /< Class selector 0 - default / best-effort forwarding.
    
      default : /< Alias for CS0.
    
      le : /< Lower effort / scavenger (RFC 8622).
    
      cs1 : /< Class selector 1 (conventionally low-priority data).
    
      af11 : /< Assured forwarding: class 1, low drop precedence.
    
      af12 : /< Assured forwarding: class 1, medium drop precedence.
    
      af13 : /< Assured forwarding: class 1, high drop precedence.
    
      cs2 : /< Class selector 2 (conventionally OAM / management).
    
      af21 : /< Assured forwarding: class 2, low drop precedence.
    
      af22 : /< Assured forwarding: class 2, medium drop precedence.
    
      af23 : /< Assured forwarding: class 2, high drop precedence.
    
      cs3 : /< Class selector 3 (conventionally call signaling).
    
      af31 : /< Assured forwarding: class 3, low drop precedence.
    
      af32 : /< Assured forwarding: class 3, medium drop precedence.
    
      af33 : /< Assured forwarding: class 3, high drop precedence.
    
      cs4 : /< Class selector 4 (conventionally real-time interactive).
    
      af41 : /< Assured forwarding: class 4, low drop precedence.
    
      af42 : /< Assured forwarding: class 4, medium drop precedence.
    
      af43 : /< Assured forwarding: class 4, high drop precedence.
    
      cs5 : /< Class selector 5 (conventionally broadcast video).
    
      voice_admit : /< Capacity-admitted EF traffic (RFC 5865).
    
      ef : /< Expedited forwarding (RFC 3246) - low-latency/low-jitter.
    
      cs6 : /< Class selector 6 (network control - use with care).
    
      cs7 : /< Class selector 7 (reserved network control).
    """
    __members__: typing.ClassVar[dict[str, Dscp]]
    af11: typing.ClassVar[Dscp]
    af12: typing.ClassVar[Dscp]
    af13: typing.ClassVar[Dscp]
    af21: typing.ClassVar[Dscp]
    af22: typing.ClassVar[Dscp]
    af23: typing.ClassVar[Dscp]
    af31: typing.ClassVar[Dscp]
    af32: typing.ClassVar[Dscp]
    af33: typing.ClassVar[Dscp]
    af41: typing.ClassVar[Dscp]
    af42: typing.ClassVar[Dscp]
    af43: typing.ClassVar[Dscp]
    cs0: typing.ClassVar[Dscp]
    cs1: typing.ClassVar[Dscp]
    cs2: typing.ClassVar[Dscp]
    cs3: typing.ClassVar[Dscp]
    cs4: typing.ClassVar[Dscp]
    cs5: typing.ClassVar[Dscp]
    cs6: typing.ClassVar[Dscp]
    cs7: typing.ClassVar[Dscp]
    default: typing.ClassVar[Dscp]
    ef: typing.ClassVar[Dscp]
    le: typing.ClassVar[Dscp]
    voice_admit: typing.ClassVar[Dscp]
    @typing.overload
    def __eq__(self, other: Dscp) -> bool:
        ...
    @typing.overload
    def __eq__(self, other: typing.Any) -> bool:
        ...
    @typing.overload
    def __ge__(self, other: Dscp) -> bool:
        ...
    @typing.overload
    def __ge__(self, other: typing.Any) -> None:
        ...
    def __getstate__(self) -> int:
        ...
    @typing.overload
    def __gt__(self, other: Dscp) -> bool:
        ...
    @typing.overload
    def __gt__(self, other: typing.Any) -> None:
        ...
    def __hash__(self) -> int:
        ...
    def __index__(self) -> int:
        ...
    def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __int__(self) -> int:
        ...
    @typing.overload
    def __le__(self, other: Dscp) -> bool:
        ...
    @typing.overload
    def __le__(self, other: typing.Any) -> None:
        ...
    @typing.overload
    def __lt__(self, other: Dscp) -> bool:
        ...
    @typing.overload
    def __lt__(self, other: typing.Any) -> None:
        ...
    @typing.overload
    def __ne__(self, other: Dscp) -> bool:
        ...
    @typing.overload
    def __ne__(self, other: typing.Any) -> bool:
        ...
    def __repr__(self) -> str:
        ...
    def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __str__(self) -> str:
        ...
    @property
    def name(self) -> str:
        ...
    @property
    def value(self) -> int:
        ...
class Socket:
    """
    *
     *   @brief Class for a generic socket with some helper functions for
     *          configuring the socket.
    """
    class Type:
        """
        Members:
        
          raw : *< Only IP headers, no TCP or UDP headers as well.
        
          dgram : *< UDP/IP socket - datagram.
        
          stream : *< TCP/IP socket - stream.
        """
        __members__: typing.ClassVar[dict[str, Socket.Type]]
        dgram: typing.ClassVar[Socket.Type]
        raw: typing.ClassVar[Socket.Type]
        stream: typing.ClassVar[Socket.Type]
        @typing.overload
        def __eq__(self, other: Socket.Type) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Socket.Type) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Socket.Type) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Socket.Type) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Socket.Type) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Socket.Type) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class Info:
        """
        *
           *  @brief Storage for socket information (address, port) with convenience
           *         functions to convert to/from POSIX structures.
        """
        def __init__(self, address: str = '', port: typing.SupportsInt | typing.SupportsIndex = 0) -> None:
            ...
        def init_ipv4(self, addr: str, prt: typing.SupportsInt | typing.SupportsIndex) -> None:
            """
            *
                 * @brief Initialize the struct as an ipv4 address/port combo.
                 * @param addr IPv4 address string
                 * @param prt port number
            """
        def update(self) -> None:
            """
            *
                 * @brief Will update address and port based on the curent data in raw.
            """
        @property
        def address(self) -> str:
            """
            *< IP address of the endpoint as a string.
            """
        @address.setter
        def address(self, arg0: str) -> None:
            ...
        @property
        def port(self) -> int:
            """
            *< Port of the endpoint as an integer.
            """
        @port.setter
        def port(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    @staticmethod
    def is_valid_fd(socket_fd: typing.SupportsInt | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Is the socket valid.
           * @param socket_fd Socket file descriptor.
           * @return True if the socket file descriptor is >= 0.
        """
    def add_multicast_group(self, multicast_group: str, interface_address: str = '') -> bool:
        """
        *
           * @brief If this is a server socket, add it to the provided the multicast
           *        group.
           *
           *         @note Multicast groups must be Class D addresses (224.0.0.0 to
           *                239.255.255.255)
           *
           *        See https://en.wikipedia.org/wiki/Multicast_address for more
           *        information.
           * @param multicast_group multicast group to join.
           * @param interface_address Optional dotted-decimal IPv4 address of the local
           *        interface on which to join the group (imr_interface) and to use for
           *        outgoing multicast (IP_MULTICAST_IF). When empty or "0.0.0.0", the OS
           *        default interface is used. Set this on multi-homed hosts so the group
           *        is joined on the desired NIC (e.g. wired instead of Wi-Fi).
           * @return True if IP_ADD_MEMBERSHIP was successfully set.
        """
    def disable_reuse(self) -> bool:
        """
        *
           * @brief Disallow sharing this address/port combination.
           * espp sockets enable address/port reuse at creation (see Socket::init), so a
           * second bind of an in-use port silently succeeds. Call this before bind()
           * when a conflict must fail loudly instead - e.g. RTPS unicast ports, where
           * each participant needs a unique port and probes the next candidate on bind
           * failure.
           * @return True if SO_REUSEADDR and SO_REUSEPORT were successfully cleared.
        """
    def enable_reuse(self) -> bool:
        """
        *
           * @brief Allow others to use this address/port combination after we're done
           *        with it.
           * @return True if SO_REUSEADDR and SO_REUSEPORT were successfully set.
        """
    def get_dscp(self) -> Dscp | None:
        """
        *
           * @brief Get the DSCP code point this socket marks its transmitted packets
           *        with (read back from IP_TOS; the lower 2 ECN bits are discarded).
           * @return the code point, or std::nullopt on failure.
        """
    def get_ipv4_info(self) -> Socket.Info | None:
        """
        *
           * @brief Get the Socket::Info for the socket.
           * @details This will call getsockname() on the socket to get the
           *          sockaddr_storage structure, and then fill out the Socket::Info
           *          structure.
           * @return Socket::Info for the socket.
        """
    def get_receive_buffer_size(self) -> int | None:
        """
        *
           * @brief Get the size of the kernel receive buffer (SO_RCVBUF).
           * @return the receive buffer size in bytes, or std::nullopt on failure.
        """
    def is_valid(self) -> bool:
        """
        *
           * @brief Is the socket valid.
           * @return True if the socket file descriptor is >= 0.
        """
    def make_multicast(self, time_to_live: typing.SupportsInt | typing.SupportsIndex = 1, loopback_enabled: typing.SupportsInt | typing.SupportsIndex = True, interface_address: str = '') -> bool:
        """
        *
           * @brief Configure the socket to be multicast (if time_to_live > 0).
           *        Sets the IP_MULTICAST_TTL (number of multicast hops allowed) and
           *        optionally configures whether this node should receive its own
           *        multicast packets (IP_MULTICAST_LOOP).
           * @param time_to_live number of multicast hops allowed (TTL).
           * @param loopback_enabled Whether to receive our own multicast packets.
           * @param interface_address Optional dotted-decimal IPv4 address of the local
           *        interface to use for *outgoing* multicast (IP_MULTICAST_IF). When
           *        empty or "0.0.0.0", the OS chooses its default multicast interface.
           *        Set this to the IP of the desired NIC on multi-homed hosts (e.g. to
           *        force multicast out a wired interface instead of Wi-Fi).
           * @return True if IP_MULTICAST_TTL and IP_MULTICAST_LOOP were set.
        """
    def native_handle(self) -> int:
        """
        *
           * @brief Get the underlying native socket file descriptor / handle.
           * @note Provided so an external event loop (e.g. SocketReactor) can add this
           *       socket to a select()/poll() set. The Socket retains ownership of the
           *       descriptor; do not close it directly.
           * @return The socket file descriptor.
        """
    def select(self, timeout: datetime.timedelta) -> int:
        """
        *
           * @brief Select on the socket for read events.
           * @param timeout how long to wait for an event.
           * @return number of events that occurred.
        """
    def set_dscp(self, dscp: Dscp) -> bool:
        """
        *
           * @brief Mark this socket's TRANSMITTED packets with a DSCP code point
           *        (applied as IP_TOS - the DSCP occupies the upper 6 bits of the
           *        TOS / Traffic Class byte, RFC 2474).
           * @note Best-effort: affects network / driver treatment of outgoing traffic
           *       (e.g. Dscp::Ef "expedited forwarding" for latency-critical flows),
           *       NOT local scheduling. Some platforms may ignore it.
           * @param dscp the code point to apply. A custom (non-standard) value can be
           *        expressed with static_cast<Dscp>(0-63); values above 63 are
           *        rejected (returns False with a log) rather than silently masked to
           *        a different code point.
           * @return True if IP_TOS was successfully set.
        """
    def set_receive_buffer_size(self, bytes: typing.SupportsInt | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Set the size of the kernel receive buffer (SO_RCVBUF).
           * @note The kernel may clamp or double the requested value.
           * @param bytes requested receive buffer size in bytes.
           * @return True if SO_RCVBUF was successfully set.
        """
    def set_receive_timeout(self, timeout: datetime.timedelta) -> bool:
        """
        *
           * @brief Set the receive timeout on the provided socket.
           * @param timeout requested timeout, must be > 0.
           * @return True if SO_RECVTIMEO was successfully set.
        """
    def set_reuse_address(self, enable: bool) -> bool:
        """
        *
           * @brief Set (or clear) SO_REUSEADDR on the socket.
           * @note Unlike enable_reuse()/disable_reuse(), this only touches SO_REUSEADDR
           *       (not SO_REUSEPORT / SO_BROADCAST).
           * @param enable True to allow address reuse, False to disallow it.
           * @return True if SO_REUSEADDR was successfully set.
        """
    def set_send_buffer_size(self, bytes: typing.SupportsInt | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Set the size of the kernel send buffer (SO_SNDBUF).
           * @note The kernel may clamp or double the requested value.
           * @param bytes requested send buffer size in bytes.
           * @return True if SO_SNDBUF was successfully set.
        """
class TcpSocket(Socket):
    """
    *
     *   @brief Class for managing sending and receiving data using TCP/IP. Can be
     *          used to create client or server sockets.
     *
     * \\section tcp_ex1 TCP Client Example
     * \\snippet socket_example.cpp TCP Client example
     * \\section tcp_ex2 TCP Server Example
     * \\snippet socket_example.cpp TCP Server example
     *
     * \\section tcp_ex3 TCP Client Response Example
     * \\snippet socket_example.cpp TCP Client Response example
     * \\section tcp_ex4 TCP Server Response Example
     * \\snippet socket_example.cpp TCP Server Response example
     *
    """
    class Config:
        """
        *
           * @brief Config struct for the TCP socket.
        """
        def __init__(self, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            *< Verbosity level for the TCP socket logger.
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
    class ConnectConfig:
        """
        *
           * @brief Config struct for connecting to a remote TCP server.
        """
        def __init__(self, ip_address: str = '', port: typing.SupportsInt | typing.SupportsIndex = 0) -> None:
            ...
        @property
        def ip_address(self) -> str:
            """
            *< Address to send data to.
            """
        @ip_address.setter
        def ip_address(self, arg0: str) -> None:
            ...
        @property
        def port(self) -> int:
            """
            *< Port number to send data to.
            """
        @port.setter
        def port(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    class TransmitConfig:
        """
        *
           * @brief Config struct for sending data to a remote TCP socket.
           * @note This is only used when waiting for a response from the remote.
        """
        @staticmethod
        def default() -> TcpSocket.TransmitConfig:
            ...
        def __init__(self, wait_for_response: bool = False, response_size: typing.SupportsInt | typing.SupportsIndex = 0, on_response_callback: collections.abc.Callable[[list[int]], None] | None = None, response_timeout: datetime.timedelta = ...) -> None:
            ...
        @property
        def on_response_callback(self) -> collections.abc.Callable[[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex]], None] | None:
            """
            *< If waiting for a response, this is an optional handler which is provided the response data.
            """
        @on_response_callback.setter
        def on_response_callback(self, arg0: collections.abc.Callable[[list[int]], None] | None) -> None:
            ...
        @property
        def response_size(self) -> int:
            """
            *< If waiting for a response, this is the maximum size response we will receive.
            """
        @response_size.setter
        def response_size(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def response_timeout(self) -> datetime.timedelta:
            """
            *< If waiting for a response, this is the maximum timeout to wait.
            """
        @response_timeout.setter
        def response_timeout(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def wait_for_response(self) -> bool:
            """
            *< Whether to wait for a response from the remote or not.
            """
        @wait_for_response.setter
        def wait_for_response(self, arg0: bool) -> None:
            ...
    def __init__(self, arg0: TcpSocket.Config) -> None:
        ...
    def accept(self) -> TcpSocket:
        """
        *
           * @brief Accept an incoming connection.
           * @note Blocks until a connection is accepted.
           * @note Must be called after listen.
           * @note This function will block until a connection is accepted.
           * @return A unique pointer to a TcpClientSession if a connection was
           *         accepted, None otherwise.
        """
    def bind(self, port: typing.SupportsInt | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Bind the socket as a server on \\p port.
           * @param port The port to which to bind the socket.
           * @return True if the socket was bound.
        """
    def close(self) -> None:
        """
        *
           * @brief Close the socket.
        """
    def connect(self, connect_config: TcpSocket.ConnectConfig) -> bool:
        """
        *
           * @brief Open a connection to the remote TCP server.
           * @param connect_config ConnectConfig struct describing the server endpoint.
           * @return True if the client successfully connected to the server.
        """
    def get_remote_info(self) -> Socket.Info:
        """
        *
           * @brief Get the remote endpoint info.
           * @return The remote endpoint info.
        """
    def is_connected(self) -> bool:
        """
        *
           * @brief Check if the socket is connected to a remote endpoint.
           * @return True if the socket is connected to a remote endpoint.
        """
    def listen(self, max_pending_connections: typing.SupportsInt | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Listen for incoming client connections.
           * @note Must be called after bind and before accept.
           * @see bind
           * @see accept
           * @param max_pending_connections Max number of allowed pending connections.
           * @return True if socket was able to start listening.
        """
    @typing.overload
    def receive(self, data: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], max_num_bytes: typing.SupportsInt | typing.SupportsIndex) -> bool:
        """
        *
           * @brief Call read on the socket, assuming it has already been configured
           *        appropriately.
           *
           * @param data Vector of bytes of received data: received straight into, then
           *        resized to the bytes received (cleared on failure). Its capacity is
           *        kept, so passing the same vector to every call allocates nothing
           *        once it holds max_num_bytes.
           * @param max_num_bytes Maximum number of bytes to receive.
           * @return True if successfully received, False otherwise.
        """
    @typing.overload
    def receive(self, data: typing.SupportsInt | typing.SupportsIndex, max_num_bytes: typing.SupportsInt | typing.SupportsIndex) -> int:
        """
        *
           * @brief Call read on the socket, assuming it has already been configured
           *        appropriately.
           * @note This function will block until max_num_bytes are received or the
           *       receive timeout is reached.
           * @note The data pointed to by data must be at least max_num_bytes in size.
           * @param data Pointer to buffer to receive data.
           * @param max_num_bytes Maximum number of bytes to receive.
           * @return Number of bytes received.
        """
    def reinit(self) -> None:
        """
        *
           * @brief Reinitialize the socket, cleaning it up if first it is already
           *        initalized.
        """
    @typing.overload
    def transmit(self, data: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], transmit_config: TcpSocket.TransmitConfig = ...) -> bool:
        """
        *
           * @brief Send data to the endpoint already connected to by TcpSocket::connect.
           *        Can be configured to block waiting for a response from the remote.
           *
           *        If response is requested, a callback can be provided in
           *        send_config which will be provided the response data for
           *        processing.
           * @param data vector of bytes to send to the remote endpoint.
           * @param transmit_config TransmitConfig struct indicating whether to wait for a
           *        response.
           * @return True if the data was sent, False otherwise.
        """
    @typing.overload
    def transmit(self, data: collections.abc.Sequence[str], transmit_config: TcpSocket.TransmitConfig = ...) -> bool:
        """
        *
           * @brief Send data to the endpoint already connected to by TcpSocket::connect.
           *        Can be configured to block waiting for a response from the remote.
           *
           *        If response is requested, a callback can be provided in
           *        send_config which will be provided the response data for
           *        processing.
           * @param data vector of bytes to send to the remote endpoint.
           * @param transmit_config TransmitConfig struct indicating whether to wait for a
           *        response.
           * @return True if the data was sent, False otherwise.
        """
    @typing.overload
    def transmit(self, data: str, transmit_config: TcpSocket.TransmitConfig = ...) -> bool:  # type: ignore[overload-cannot-match]
        """
        *
           * @brief Send data to the endpoint already connected to by TcpSocket::connect.
           *        Can be configured to block waiting for a response from the remote.
           *
           *        If response is requested, a callback can be provided in
           *        send_config which will be provided the response data for
           *        processing.
           * @param data string view of bytes to send to the remote endpoint.
           * @param transmit_config TransmitConfig struct indicating whether to wait for a
           *        response.
           * @return True if the data was sent, False otherwise.
        """
    @typing.overload
    def transmit(self, data: typing_extensions.Buffer, transmit_config: TcpSocket.TransmitConfig = ...) -> bool:
        """
        *
           * @brief Send data to the endpoint already connected to by TcpSocket::connect.
           *        Can be configured to block waiting for a response from the remote.
           *
           *        If response is requested, a callback can be provided in
           *        send_config which will be provided the response data for
           *        processing.
           * @param data span of bytes to send to the remote endpoint.
           * @param transmit_config TransmitConfig struct indicating whether to wait for a
           *        response.
           * @return True if the data was sent, False otherwise.
        """
class UdpSocket(Socket):
    """
    *
     *   @brief Class for managing sending and receiving data using UDP/IP. Can be
     *          used to create client or server sockets.
     *
     *   See
     *   https://github.com/espressif/esp-idf/tree/master/examples/protocols/sockets/udp_multicast
     *   for more information on udp multicast sockets.
     *
     * \\section udp_ex1 UDP Client Example
     * \\snippet socket_example.cpp UDP Client example
     * \\section udp_ex2 UDP Server Example
     * \\snippet socket_example.cpp UDP Server example
     *
     * \\section udp_ex3 UDP Client Response Example
     * \\snippet socket_example.cpp UDP Client Response example
     * \\section udp_ex4 UDP Server Response Example
     * \\snippet socket_example.cpp UDP Server Response example
     *
     * \\section udp_ex5 UDP Multicast Client Example
     * \\snippet socket_example.cpp UDP Multicast Client example
     * \\section udp_ex6 UDP Multicast Server Example
     * \\snippet socket_example.cpp UDP Multicast Server example
     *
    """
    class ReceiveConfig:
        """
        """
        def __init__(self, port: typing.SupportsInt | typing.SupportsIndex = 0, buffer_size: typing.SupportsInt | typing.SupportsIndex = 0, is_multicast_endpoint: bool = False, multicast_group: str = '', multicast_interface: str = '', on_receive_callback: collections.abc.Callable[[list[int], Socket.Info], collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex] | None] | None = None, band: QosBand = QosBand.normal, dscp: Dscp | None = None) -> None:
            ...
        @property
        def band(self) -> QosBand:
            """
            *< Priority band for dispatching this socket's receive handling when registered on an espp::SocketReactor (unused by start_receiving(), which owns a dedicated task). Normal (the default) preserves the pre-band FIFO dispatch behavior.
            """
        @band.setter
        def band(self, arg0: QosBand) -> None:
            ...
        @property
        def buffer_size(self) -> int:
            """
            *< Max size of data we can receive at one time.
            """
        @buffer_size.setter
        def buffer_size(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def dscp(self) -> Dscp | None:
            """
            *< Optional DSCP code point to mark this socket's TRANSMITTED packets with (applied as IP_TOS by espp::SocketReactor at registration, best-effort). Affects network / driver treatment of outgoing traffic (e.g. Dscp::Ef "expedited forwarding" for latency-critical flows, Dscp::Af41), NOT local scheduling - use `band` for that. A non-standard code point can be expressed with static_cast<Dscp>(0-63); out-of-range values are rejected with a warning.
            """
        @dscp.setter
        def dscp(self, arg0: Dscp | None) -> None:
            ...
        @property
        def is_multicast_endpoint(self) -> bool:
            """
            *< Whether this should be a multicast endpoint.
            """
        @is_multicast_endpoint.setter
        def is_multicast_endpoint(self, arg0: bool) -> None:
            ...
        @property
        def multicast_group(self) -> str:
            """
            *< If this is a multicast endpoint, this is the group it belongs to.
            """
        @multicast_group.setter
        def multicast_group(self, arg0: str) -> None:
            ...
        @property
        def multicast_interface(self) -> str:
            """
            *< Optional local IPv4 interface address on which to join the multicast group and receive its traffic. Empty/"0.0.0.0" lets the OS pick the default interface; set it on multi-homed hosts to bind multicast to a specific NIC (e.g. wired vs Wi-Fi).
            """
        @multicast_interface.setter
        def multicast_interface(self, arg0: str) -> None:
            ...
        @property
        def on_receive_callback(self) -> collections.abc.Callable[[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], Socket.Info], list[int] | None] | None:
            """
            *< Function containing business logic to handle data received.
            """
        @on_receive_callback.setter
        def on_receive_callback(self, arg0: collections.abc.Callable[[list[int], Socket.Info], collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex] | None] | None) -> None:
            ...
        @property
        def port(self) -> int:
            """
            *< Port number to bind to / receive from.
            """
        @port.setter
        def port(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    class SendConfig:
        """
        """
        def __init__(self, ip_address: str = '', port: typing.SupportsInt | typing.SupportsIndex = 0, is_multicast_endpoint: bool = False, multicast_interface: str = '', wait_for_response: bool = False, response_size: typing.SupportsInt | typing.SupportsIndex = 0, on_response_callback: collections.abc.Callable[[list[int]], None] | None = None, response_timeout: datetime.timedelta = ...) -> None:
            ...
        @property
        def ip_address(self) -> str:
            """
            *< Address to send data to.
            """
        @ip_address.setter
        def ip_address(self, arg0: str) -> None:
            ...
        @property
        def is_multicast_endpoint(self) -> bool:
            """
            *< Whether this should be a multicast endpoint.
            """
        @is_multicast_endpoint.setter
        def is_multicast_endpoint(self, arg0: bool) -> None:
            ...
        @property
        def multicast_interface(self) -> str:
            """
            *< Optional local IPv4 interface address to use for outgoing multicast (IP_MULTICAST_IF). Empty/"0.0.0.0" lets the OS pick the default interface; set it on multi-homed hosts to send multicast out a specific NIC (e.g. wired vs Wi-Fi).
            """
        @multicast_interface.setter
        def multicast_interface(self, arg0: str) -> None:
            ...
        @property
        def on_response_callback(self) -> collections.abc.Callable[[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex]], None] | None:
            """
            *< If waiting for a response, this is an optional handler which is provided the response data.
            """
        @on_response_callback.setter
        def on_response_callback(self, arg0: collections.abc.Callable[[list[int]], None] | None) -> None:
            ...
        @property
        def port(self) -> int:
            """
            *< Port number to send data to.
            """
        @port.setter
        def port(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def response_size(self) -> int:
            """
            *< If waiting for a response, this is the maximum size response we will receive.
            """
        @response_size.setter
        def response_size(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def response_timeout(self) -> datetime.timedelta:
            """
            *< If waiting for a response, this is the maximum timeout to wait.
            """
        @response_timeout.setter
        def response_timeout(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def wait_for_response(self) -> bool:
            """
            *< Whether to wait for a response from the remote or not.
            """
        @wait_for_response.setter
        def wait_for_response(self, arg0: bool) -> None:
            ...
    class Config:
        """
        """
        def __init__(self, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            *< Verbosity level for the UDP socket logger.
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
    def __init__(self, arg0: UdpSocket.Config) -> None:
        ...
    def bind(self, receive_config: UdpSocket.ReceiveConfig) -> bool:
        """
        *
           * @brief Bind the socket as a server according to \\p receive_config (bind to
           *        the port and, if requested, join the multicast group), without
           *        starting any receive thread.
           * @note This is called for you by start_receiving(). Use it directly when
           *       driving the socket from an external event loop such as
           *       espp::SocketReactor, which reads the socket itself.
           * @param receive_config ReceiveConfig describing the port / multicast setup.
           *        Its callback / buffer_size fields are not used by this method.
           * @return True if the socket was bound (and joined the group, if multicast).
        """
    def receive(self, max_num_bytes: typing.SupportsInt | typing.SupportsIndex, data: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], remote_info: Socket.Info) -> bool:
        """
        *
           * @brief Call recvfrom on the socket, assuming it has already been
           *        configured appropriately.
           *
           * @param max_num_bytes Maximum number of bytes to receive.
           * @param data Vector of bytes of received data: the datagram is received
           *        straight into it and it is then resized to the bytes received
           *        (cleared on failure). Its capacity is kept, so passing the same
           *        vector to every call allocates nothing once it holds
           *        max_num_bytes.
           * @param remote_info Socket::Info containing the sender's information. This
           *        will be populated with the information about the sender.
           * @return True if successfully received, False otherwise.
        """
    @typing.overload
    def send(self, data: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], send_config: UdpSocket.SendConfig) -> bool:
        """
        *
           * @brief Send data to the endpoint specified by the send_config.
           *        Can be configured to multicast (within send_config) and can be
           *        configured to block waiting for a response from the remote.
           *
           *        @note in the case of multicast, it will block only until the first
           *              response.
           *
           *        If response is requested, a callback can be provided in
           *        send_config which will be provided the response data for
           *        processing.
           * @param data vector of bytes to send to the remote endpoint.
           * @param send_config SendConfig struct indicating where to send and whether
           *        to wait for a response.
           * @return True if the data was sent, False otherwise.
        """
    @typing.overload
    def send(self, data: str, send_config: UdpSocket.SendConfig) -> bool:
        """
        *
           * @brief Send data to the endpoint specified by the send_config.
           *        Can be configured to multicast (within send_config) and can be
           *        configured to block waiting for a response from the remote.
           *
           *        @note in the case of multicast, it will block only until the first
           *              response.
           *
           *        If response is requested, a callback can be provided in
           *        send_config which will be provided the response data for
           *        processing.
           * @param data String view of bytes to send to the remote endpoint.
           * @param send_config SendConfig struct indicating where to send and whether
           *        to wait for a response.
           * @return True if the data was sent, False otherwise.
        """
    @typing.overload
    def send(self, data: typing_extensions.Buffer, send_config: UdpSocket.SendConfig) -> bool:
        """
        *
           * @brief Send data to the endpoint specified by the send_config.
           *        Can be configured to multicast (within send_config) and can be
           *        configured to block waiting for a response from the remote.
           *
           *        @note in the case of multicast, it will block only until the first
           *              response.
           *
           *        If response is requested, a callback can be provided in
           *        send_config which will be provided the response data for
           *        processing.
           * @param data std::span of bytes to send to the remote endpoint.
           * @param send_config SendConfig struct indicating where to send and whether
           *        to wait for a response.
           * @return True if the data was sent, False otherwise.
        """
    def start_receiving(self, task_config: Task.BaseConfig, receive_config: UdpSocket.ReceiveConfig) -> bool:
        """
        *
           * @brief Configure a server socket and start a thread to continuously
           *        receive and handle data coming in on that socket.
           *
           * @param task_config Task::BaseConfig struct for configuring the receive task.
           * @param receive_config ReceiveConfig struct with socket and callback info.
           * @return True if the socket was created and task was started, False otherwise.
        """
    def stop_receiving(self) -> None:
        """
        / Stop the receive task, if one is running, and close the socket.
        """
class Timer:
    """
    / @brief A timer that can be used to schedule tasks to run at a later time.
    / @details A timer can be used to schedule a task to run at a later time.
    /          The timer will run in the background and will call the task when
    /          the time is up. The timer can be canceled at any time. A timer
    /          can be configured to run once or to repeat.
    /
    /          The timer uses a task to run in the background. The task will
    /          sleep until the timer is ready to run. When the timer is ready to
    /          run, the task will call the callback function. The callback
    /          function can return True to cancel the timer or False to keep the
    /          timer running. If the timer is configured to repeat, then the
    /          callback function will be called again after the period has
    /          elapsed. If the timer is configured to run once, then the
    /          callback function will only be called once.
    /
    /          The timer can be configured to start automatically when it is
    /          constructed. If the timer is not configured to start
    /          automatically, then the timer can be started by calling start().
    /          The timer can be canceled at any time by calling cancel().
    /
    / @note The timer uses a task to run in the background, so the timer
    /       callback function will be called in the context of the task. The
    /       timer callback function should not block for a long time because it
    /       will block the task. If the timer callback function blocks for a
    /       long time, then the timer will not be able to keep up with the
    /       period.
    /
    / @note Timing resolution. On ESP / FreeRTOS the timer waits on the
    /       scheduler, which can only resolve time to a single tick
    /       (1 / CONFIG_FREERTOS_HZ seconds; e.g. 10 ms at the 100 Hz default,
    /       1 ms at 1000 Hz). A period or delay that is shorter than - or within
    /       a couple of ticks of - the tick period cannot be honored accurately:
    /       it will be rounded up to a whole number of ticks and can jitter by up
    /       to a full tick. The constructor, set_period() and start(delay) log a
    /       warning when the requested period/delay is at or near the tick
    /       period. For sub-tick or highly accurate periodic work, either raise
    /       CONFIG_FREERTOS_HZ or use the esp_timer-based HighResolutionTimer
    /       instead. The timer schedules against an absolute wake-up time (the
    /       k-th callback targets start + k*period), so it does not accumulate
    /       drift even when individual iterations jitter.
    /
    / \\section timer_ex1 Timer Example 1
    / \\snippet timer_example.cpp timer example
    / \\section timer_ex2 Timer Watchdog Example
    / \\snippet timer_example.cpp timer watchdog example
    / \\section timer_ex3 Timer Delay Example
    / \\snippet timer_example.cpp timer delay example
    / \\section timer_ex4 Oneshot Timer Example
    / \\snippet timer_example.cpp timer oneshot example
    / \\section timer_ex5 Timer Cancel Itself Example
    / \\snippet timer_example.cpp timer cancel itself example
    / \\section timer_ex6 Oneshot Timer Cancel Itself Then Start again with Delay Example
    / \\snippet timer_example.cpp timer oneshot restart example
    / \\section timer_ex7 Timer Update Period Example
    / \\snippet timer_example.cpp timer update period example
    / \\section timer_ex8 Timer AdvancedConfig Example
    / \\snippet timer_example.cpp timer advanced config example
    """
    class Config:
        """
        / @brief The configuration for the timer.
        """
        def __init__(self, name: str = '', period: datetime.timedelta = ..., delay: datetime.timedelta = ..., callback: collections.abc.Callable[[], bool] | None = None, auto_start: bool = True, stack_size_bytes: typing.SupportsInt | typing.SupportsIndex = 4096, priority: typing.SupportsInt | typing.SupportsIndex = 0, core_id: typing.SupportsInt | typing.SupportsIndex = -1, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def auto_start(self) -> bool:
            """
            /< If True, the timer will start automatically when constructed.
            """
        @auto_start.setter
        def auto_start(self, arg0: bool) -> None:
            ...
        @property
        def callback(self) -> collections.abc.Callable[[], bool] | None:
            """
            /< The callback function to call when the timer expires.
            """
        @callback.setter
        def callback(self, arg0: collections.abc.Callable[[], bool] | None) -> None:
            ...
        @property
        def core_id(self) -> int:
            """
            /< Core ID of the timer, -1 means it is not pinned to any core.
            """
        @core_id.setter
        def core_id(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def delay(self) -> datetime.timedelta:
            """
            /< The delay before the first execution of the timer callback after start() is called.
            """
        @delay.setter
        def delay(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< The log level for the timer.
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def name(self) -> str:
            """
            /< The name of the timer.
            """
        @name.setter
        def name(self, arg0: str) -> None:
            ...
        @property
        def period(self) -> datetime.timedelta:
            """
            /< The period of the timer. If 0, the timer callback will only be called once.
            """
        @period.setter
        def period(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def priority(self) -> int:
            """
            /< Priority of the timer, 0 is lowest priority on ESP / FreeRTOS.
            """
        @priority.setter
        def priority(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def stack_size_bytes(self) -> int:
            """
            /< The stack size of the task that runs the timer.
            """
        @stack_size_bytes.setter
        def stack_size_bytes(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    class AdvancedConfig:
        """
        / @brief Advanced configuration for the timer.
        """
        def __init__(self, period: datetime.timedelta = ..., delay: datetime.timedelta = ..., callback: collections.abc.Callable[[], bool] | None = None, auto_start: bool = True, task_config: Task.BaseConfig = ..., log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def auto_start(self) -> bool:
            """
            /< If True, the timer will start automatically when constructed.
            """
        @auto_start.setter
        def auto_start(self, arg0: bool) -> None:
            ...
        @property
        def callback(self) -> collections.abc.Callable[[], bool] | None:
            """
            /< The callback function to call when the timer expires.
            """
        @callback.setter
        def callback(self, arg0: collections.abc.Callable[[], bool] | None) -> None:
            ...
        @property
        def delay(self) -> datetime.timedelta:
            """
            /< The delay before the first execution of the timer callback after start() is called.
            """
        @delay.setter
        def delay(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< The log level for the timer.
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def period(self) -> datetime.timedelta:
            """
            /< The period of the timer. If 0, the timer callback will only be called once.
            """
        @period.setter
        def period(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def task_config(self) -> Task.BaseConfig:
            """
            /< The task configuration for the timer.
            """
        @task_config.setter
        def task_config(self, arg0: Task.BaseConfig) -> None:
            ...
    @typing.overload
    def __init__(self, arg0: Timer.Config) -> None:
        ...
    @typing.overload
    def __init__(self, arg0: Timer.AdvancedConfig) -> None:
        ...
    def cancel(self) -> None:
        """
        / @brief Cancel the timer.
        / @details Cancels the timer.
        """
    def is_running(self) -> bool:
        """
        / @brief Check if the timer is running.
        / @details Checks if the timer is running.
        / @return True if the timer is running, False otherwise.
        """
    def set_period(self, period: datetime.timedelta) -> None:
        """
        / @brief Set the period of the timer.
        / @details Sets the period of the timer.
        / @param period The period of the timer.
        / @note If the period is 0, the timer will run once.
        / @note If the period is negative, the period will not be set / updated.
        / @note If the timer is running, the period will be updated after the
        /       current period has elapsed.
        """
    @typing.overload
    def start(self) -> bool:
        """
        / @brief Start the timer.
        / @details Starts the timer. Does nothing if the timer is already running.
        / @return True if the timer was started or is already running, False if the
        /         timer could not be started.
        """
    @typing.overload
    def start(self, delay: datetime.timedelta) -> bool:
        """
        / @brief Start the timer with a delay.
        / @details Starts the timer with a delay. If the timer is already running,
        /          this will cancel the timer and start it again with the new
        /          delay. If the timer is not running, this will start the timer
        /          with the delay. Overwrites any previous delay that might have
        /          been set.
        / @param delay The delay before the first execution of the timer callback.
        / @return True if the timer was started or restarted, False if the timer
        /         could not be started.
        """
    def stop(self) -> None:
        """
        / @brief Stop the timer, same as cancel().
        / @details Stops the timer, same as cancel().
        """
class EventManager:
    """
    *
     * @brief Singleton class for managing events. Provides mechanisms for
     *        anonymous publish / subscribe interactions - enabling one to one,
     *        one to many, many to one, and many to many data distribution with
     *        loose coupling and low overhead. Each topic runs a thread for that
     *        topic's subscribers, executing all the callbacks in sequence and
     *        then going to sleep again until new data is published.
     *
     * @note In c++ objects, it's recommended to call the
     *       add_publisher/add_subscriber functions in the class constructor and
     *       then to call the remove_publisher/remove_subscriber functions in the
     *       class destructor. When remove_subscriber() returns, the callback is
     *       not running and will not be called again, so the object can be
     *       destroyed safely right after it (see remove_subscriber() for the two
     *       cases where it can't wait).
     *
     * @note Every function is thread safe and can be called from any thread,
     *       including from inside a subscriber callback (for example a callback
     *       that removes its own subscription). remove_subscriber() and clear()
     *       wait for a callback they remove that is running on another thread to
     *       return, so don't call them while holding a lock which that callback
     *       takes. They wait at the topic task's priority: a high priority caller
     *       can be held up by a topic whose task has a low priority
     *       (Task::BaseConfig::priority, 0 by default), so give the topic's
     *       task_config a priority that suits the code removing its subscribers.
     *
     * @note Data published on a topic is queued and delivered in order on the
     *       topic's thread. Data still queued when the topic's last subscriber is
     *       removed is dropped. When C++ exceptions are enabled, an exception
     *       thrown by a callback is logged and the other callbacks still run.
     *
     * @note It is recommended (unless you are only interested in events and not
     *       data or are only needing to transmit actual strings) to use a
     *       serialization library (such as espp::serialization - which wraps
     *       alpaca) to serialize your data structures to bytes when publishing
     *       and then deserialize your data from bytes in the subscriber
     *       callbacks.
     *
     * \\section event_manager_ex1 Event Manager Example
     * \\snippet event_manager_example.cpp event manager example
    """
    @staticmethod
    def get() -> EventManager:
        """
        *
           * @brief Get the singleton instance of the EventManager.
           * @return A reference to the EventManager singleton.
        """
    def add_publisher(self, topic: str, component: str) -> bool:
        """
        *
           * @brief Register a publisher for \\p component on \\p topic.
           * @param topic Topic name for the data being published.
           * @param component Name of the component publishing data.
           * @return True if the publisher was added, False if it was already
           *         registered for that component.
        """
    @typing.overload
    def add_subscriber(self, topic: str, component: str, callback: collections.abc.Callable[[list[int]], None], stack_size_bytes: typing.SupportsInt | typing.SupportsIndex = 8192) -> bool:
        """
        *
           * @brief Register a subscriber for \\p component on \\p topic.
           * @param topic Topic name for the data being subscribed to.
           * @param component Name of the component subscribing to the data.
           * @param callback The event_callback_fn to be called when receiving data on
           *        \\p topic.
           * @param stack_size_bytes The stack size in bytes to use for the subscriber
           * @note The stack size is only used when the topic's thread is created. If
           *       a subscriber is already registered for that topic (or the topic's
           *       thread is still finishing a delivery after its last subscriber was
           *       removed, and is reused), the stack size is ignored.
           * @return True if the subscriber was added, False if it was already
           *         registered for that component, the callback is empty, clear() is
           *         running, or the topic's thread could not be started.
        """
    @typing.overload
    def add_subscriber(self, topic: str, component: str, callback: collections.abc.Callable[[list[int]], None], task_config: Task.BaseConfig) -> bool:
        """
        *
           * @brief Register a subscriber for \\p component on \\p topic.
           * @param topic Topic name for the data being subscribed to.
           * @param component Name of the component subscribing to the data.
           * @param callback The event_callback_fn to be called when receiving data on
           *        \\p topic.
           * @param task_config The task configuration to use for the subscriber.
           * @note The task_config is only used when the topic's thread is created. If
           *       a subscriber is already registered for that topic (or the topic's
           *       thread is still finishing a delivery after its last subscriber was
           *       removed, and is reused), the task_config is ignored.
           * @return True if the subscriber was added, False if it was already
           *         registered for that component, the callback is empty, clear() is
           *         running, or the topic's thread could not be started.
        """
    def clear(self) -> None:
        """
        *
           * @brief Remove every publisher and subscriber and stop every topic's
           *        thread.
           * @details Waits for callbacks running on other threads to return (except
           *          in the two cases described in remove_subscriber()).
           *          add_subscriber() returns False while it runs. The EventManager
           *          can be used again afterwards.
        """
    def publish(self, topic: str, data: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex]) -> bool:
        """
        *
           * @brief Publish \\p data on \\p topic.
           * @param topic Topic to publish data on.
           * @param data Data to publish, within a vector container.
           * @return True if \\p data was successfully published to \\p topic, False
           *         otherwise. Publish will not occur (and will return False) if
           *         there are no subscribers for this topic.
        """
    def remove_publisher(self, topic: str, component: str) -> bool:
        """
        *
           * @brief Remove \\p component's publisher for \\p topic.
           * @param topic The topic that \\p component was publishing on.
           * @param component The component for which the publisher was registered.
           * @return True if the publisher was removed, False if it was not
           *         registered.
        """
    def remove_subscriber(self, topic: str, component: str) -> bool:
        """
        *
           * @brief Remove \\p component's subscriber for \\p topic.
           * @details When it returns, the callback is not running and will not be
           *          called again, and it has been destroyed unless it was still
           *          running (it is then destroyed on the topic's thread once it
           *          returns). It can't wait for the callback in two cases, which
           *          would deadlock: when called from that callback itself, and when
           *          the callback is waiting in turn for the calling thread (callbacks
           *          of two topics removing each other's subscribers). Removing the
           *          topic's last subscriber stops the topic's thread and drops any
           *          data still queued for it.
           * @param topic The topic that \\p component was subscribing to.
           * @param component The component for which the subscriber was registered.
           * @return True if the subscriber was removed, False if it was not
           *         registered. It waits for the callback in both cases: one that
           *         removed itself (or that clear() removed) can still be running.
        """
class TrajectoryPlanner:
    """
    *
     *  @brief Converts normalized joystick velocity commands into smooth,
     *         dynamically feasible chassis motion commands (v, w).
     *
     *  The planner is drive-system independent -- it does not know about wheel
     *  geometry or kinematics. It only enforces velocity, acceleration, and
     *  jerk limits on chassis-level commands. The downstream kinematics layer
     *  converts (v_ref, w_ref) into individual motor commands.
     *
     *  ### Algorithm
     *  The jerk-limited mode uses a discrete optimal-control approach: at each
     *  step the planner computes the minimum velocity-change distance needed to
     *  decelerate the current acceleration to zero, then decides whether to
     *  accelerate, maintain, or decelerate to land exactly on the target without
     *  overshoot -- equivalent to a time-optimal S-curve under jerk and
     *  acceleration constraints.
     *
     *  ### Profiles
     *  Motion limits are grouped into two MotionProfile objects inside Config:
     *  - **driving_profile** -- used whenever the target is non-zero.
     *  - **stopping_profile** -- used when the target is (0, 0). Setting jerk to 0
     *    gives a trapezoidal stop; higher acceleration gives faster, firmer braking.
     *
     *  A MotionProfile selects its mode automatically:
     *  - **Trapezoidal**: `max_linear_jerk == 0 && max_angular_jerk == 0`
     *  - **S-curve**: either jerk field is non-zero
     *
     *  ### Timing
     *  Two independent timers run internally:
     *  - **planning timer** -- calls `update()` at `planning_period` (default 20 ms / 50 Hz).
     *    Recommended range: 5-200 ms on microcontrollers.
     *  - **callback task** -- fires `output_callback` on every `update()` that produces a
     *    new output value (CV-notified by the planning timer); no separate period needed.
     *
     *  This class is thread-safe: set_target(), get_target(), output(), stop(),
     *  and reset() may be called from different threads concurrently.
     *
     * \\section trajectory_planner_ex0 Quick-Start: Full Public API
     * \\snippet trajectory_planner_example.cpp trajectory_planner quickstart
     * \\section trajectory_planner_ex1 S-Curve Driving / Trapezoidal Stop
     * \\snippet trajectory_planner_example.cpp trajectory_planner example
     * \\section trajectory_planner_ex2 High-Speed S-Curve with Centripetal Limiting
     * \\snippet trajectory_planner_example.cpp trajectory_planner jerk example
     * \\section trajectory_planner_ex3 Constraint Validation
     * \\snippet trajectory_planner_example.cpp trajectory_planner validation
    """
    class MotionCommand:
        """
        *
           * @brief Chassis motion command produced by the planner.
        """
        def __init__(self, linear_velocity: typing.SupportsFloat | typing.SupportsIndex = 0.0, angular_velocity: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        @property
        def angular_velocity(self) -> float:
            """
            *< Angular velocity reference (rad/s).
            """
        @angular_velocity.setter
        def angular_velocity(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def linear_velocity(self) -> float:
            """
            *< Linear velocity reference (m/s).
            """
        @linear_velocity.setter
        def linear_velocity(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class MotionProfile:
        """
        *
           * @brief Acceleration and jerk limits for one phase of motion.
           *
           * Set max_linear_jerk / max_angular_jerk to 0 for a trapezoidal (ramp)
           * profile, or to a positive value for an S-curve profile. The choice is per
           * axis: a profile may be jerk-limited on one axis and trapezoidal on the
           * other.
           *
           * @note Using a trapezoidal stopping profile (jerk = 0) is recommended to
           *       avoid S-curve overshoot past zero when the planner decelerates from
           *       a jerk-limited driving phase. The hand-off between the profiles is
           *       continuous: the next step always resumes from the acceleration
           *       actually applied on the previous one, and an acceleration beyond the
           *       new profile's limit is wound back at that profile's jerk limit.
        """
        def __init__(self, max_linear_acceleration: typing.SupportsFloat | typing.SupportsIndex = 0.0, max_angular_acceleration: typing.SupportsFloat | typing.SupportsIndex = 0.0, max_linear_jerk: typing.SupportsFloat | typing.SupportsIndex = 0.0, max_angular_jerk: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        @property
        def max_angular_acceleration(self) -> float:
            """
            *< Angular acceleration limit (rad/s^2).
            """
        @max_angular_acceleration.setter
        def max_angular_acceleration(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def max_angular_jerk(self) -> float:
            """
            *< Angular jerk limit (rad/s^3). 0 = trapezoidal.
            """
        @max_angular_jerk.setter
        def max_angular_jerk(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def max_linear_acceleration(self) -> float:
            """
            *< Linear acceleration limit (m/s^2).
            """
        @max_linear_acceleration.setter
        def max_linear_acceleration(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def max_linear_jerk(self) -> float:
            """
            *< Linear jerk limit (m/s^3). 0 = trapezoidal.
            """
        @max_linear_jerk.setter
        def max_linear_jerk(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class Config:
        """
        *
           * @brief Configuration for the TrajectoryPlanner.
        """
        def __init__(self, max_linear_velocity: typing.SupportsFloat | typing.SupportsIndex = 1.0, max_reverse_linear_velocity: typing.SupportsFloat | typing.SupportsIndex = 0.0, max_angular_velocity: typing.SupportsFloat | typing.SupportsIndex = 3.141590118408203, driving_profile: TrajectoryPlanner.MotionProfile = ..., stopping_profile: TrajectoryPlanner.MotionProfile = ..., enforce_motion_envelope: bool = False, max_centripetal_acceleration: typing.SupportsFloat | typing.SupportsIndex = 0.10000000149011612, output_callback: collections.abc.Callable[[TrajectoryPlanner.MotionCommand], None] | None = None, planning_period: datetime.timedelta = ..., planning_task_config: Task.BaseConfig = ..., callback_task_config: Task.BaseConfig = ..., auto_start: bool = True, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def auto_start(self) -> bool:
            """
            *< Start the planning task in the constructor. False = manual mode: nothing runs until start_task(), or you call update(dt) yourself (a simulation, or your own control loop); the output_callback is only called by the task.
            """
        @auto_start.setter
        def auto_start(self, arg0: bool) -> None:
            ...
        @property
        def callback_task_config(self) -> Task.BaseConfig:
            """
            *< Underlying task config for the callback timer.
            """
        @callback_task_config.setter
        def callback_task_config(self, arg0: Task.BaseConfig) -> None:
            ...
        @property
        def driving_profile(self) -> TrajectoryPlanner.MotionProfile:
            """
            *< Accel/jerk limits used when target != (0, 0).
            """
        @driving_profile.setter
        def driving_profile(self, arg0: TrajectoryPlanner.MotionProfile) -> None:
            ...
        @property
        def enforce_motion_envelope(self) -> bool:
            """
            *< When True, enforces (v/vmax)^2+(w/wmax)^2<=1 on output to prevent infeasible combined commands.
            """
        @enforce_motion_envelope.setter
        def enforce_motion_envelope(self, arg0: bool) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            *< Logger verbosity.
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def max_angular_velocity(self) -> float:
            """
            *< Maximum angular velocity magnitude (rad/s).
            """
        @max_angular_velocity.setter
        def max_angular_velocity(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def max_centripetal_acceleration(self) -> float:
            """
            *< Maximum centripetal acceleration |v*w| (m/s^2). 0 disables the limit. Both v and w are scaled proportionally when the limit is exceeded.
            """
        @max_centripetal_acceleration.setter
        def max_centripetal_acceleration(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def max_linear_velocity(self) -> float:
            """
            *< Maximum forward linear velocity (m/s): the speed at full forward stick.
            """
        @max_linear_velocity.setter
        def max_linear_velocity(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def max_reverse_linear_velocity(self) -> float:
            """
            *< Maximum reverse linear velocity (m/s): the speed at full reverse stick. 0 = the same as max_linear_velocity (symmetric).
            """
        @max_reverse_linear_velocity.setter
        def max_reverse_linear_velocity(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_callback(self) -> collections.abc.Callable[[TrajectoryPlanner.MotionCommand], None] | None:
            """
            *< Optional callback invoked after each update() with the latest MotionCommand output. Leave as None to disable.
            """
        @output_callback.setter
        def output_callback(self, arg0: collections.abc.Callable[[TrajectoryPlanner.MotionCommand], None] | None) -> None:
            ...
        @property
        def planning_period(self) -> datetime.timedelta:
            """
            *< Planner update rate (default 50 Hz). Recommended: 5-200 ms on microcontrollers.
            """
        @planning_period.setter
        def planning_period(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def planning_task_config(self) -> Task.BaseConfig:
            """
            *< Underlying task config for the timer.
            """
        @planning_task_config.setter
        def planning_task_config(self, arg0: Task.BaseConfig) -> None:
            ...
        @property
        def stopping_profile(self) -> TrajectoryPlanner.MotionProfile:
            """
            *< Accel/jerk limits used when target == (0, 0). Set jerk to 0 here for a clean trapezoidal stop with no overshoot. Higher acceleration than the driving profile gives faster, firmer braking.
            """
        @stopping_profile.setter
        def stopping_profile(self, arg0: TrajectoryPlanner.MotionProfile) -> None:
            ...
    def __init__(self, arg0: TrajectoryPlanner.Config) -> None:
        ...
    def get_config(self) -> TrajectoryPlanner.Config:
        """
        *
           * @brief Get the current configuration.
           * @return Const reference to the active Config.
        """
    def get_target(self) -> tuple[float, float]:
        """
        *
           * @brief Get the current normalized velocity target.
           * @note  If enforce_motion_envelope is enabled the stored target may differ
           *        from the value passed to set_target() (it is projected onto the unit circle).
           *        A negative linear target is normalized by the reverse limit, so -1 is
           *        full reverse stick whatever the two limits are.
           * @return Pair of {linear, angular} in [-1, +1].
        """
    def is_running(self) -> bool:
        """
        *
           * @brief Check whether the periodic update task is currently running.
           * @return True if the task is running.
        """
    def output(self) -> TrajectoryPlanner.MotionCommand:
        """
        *
           * @brief Get the current smoothed motion command.
           * @return MotionCommand containing the trajectory-limited (v_ref, w_ref).
        """
    def reset(self) -> None:
        """
        *
           * @brief Reset velocity, acceleration state, and target to zero immediately.
           *
           * The next call to output() will return (0, 0). Use after an emergency stop
           * or before re-initialising with a new configuration.
        """
    def set_config(self, config: TrajectoryPlanner.Config, reset_state: bool = True) -> bool:
        """
        *
           * @brief Update the planner configuration.
           * @param config New configuration parameters.
           * @param reset_state If True (default), resets velocity/acceleration state to zero.
           * @return True if the configuration was successfully applied.
        """
    def set_target(self, linear: typing.SupportsFloat | typing.SupportsIndex, angular: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Set the desired chassis velocity target using normalized joystick inputs.
           *
           * Both inputs are in the range [-1, +1] and are scaled internally:
           * @code
           *   v_target  = linear  * max_linear_velocity          (linear >= 0)
           *   v_target  = linear  * max_reverse_linear_velocity  (linear < 0; = max_linear_velocity when 0)
           *   w_target  = angular * max_angular_velocity
           * @endcode
           * Values outside [-1, +1] are clamped before scaling.
           *
           * @param linear  Normalized linear velocity command  [-1, +1].
           *                +1 = full forward, -1 = full reverse.
           * @param angular Normalized angular velocity command [-1, +1].
           *                +1 = full left turn, -1 = full right turn.
        """
    def start_task(self) -> bool:
        """
        *
           * @brief Start the periodic planning and callback timers.
           *
           * The planning timer calls update() at Config::planning_period.
           * The callback task fires output_callback whenever update() produces new output.
           * Has no effect if the timers are already running.
           *
           * @return True if both timers were started successfully.
        """
    def stop(self) -> None:
        """
        *
           * @brief Command the planner to decelerate to a full stop.
           *
           * Equivalent to set_target(0, 0). The planner ramps down respecting all
           * configured limits rather than cutting output immediately.
        """
    def stop_task(self) -> bool:
        """
        *
           * @brief Stop the periodic planning and callback timers (joins their tasks).
           *
           * The planner can be started again with start_task(); the destructor stops
           * them itself.
           *
           * @return True if the task was stopped, False if it was not running.
        """
    def update(self, dt: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Advance the planner by one time step.
           *
           * Called by the periodic task. Without the task (Config::auto_start False,
           * or after stop_task()), call it yourself from your own control loop or a
           * simulation, then read output(): a deterministic, clock-free step.
           *
           * @param dt Time step in seconds. Must be > 0; ignored otherwise.
        """
class ThreadPool:
    """
    *
     * @brief A thread pool that dispatches submitted jobs to a fixed set of worker
     *        threads, with bucketed priority bands (espp::QosBand).
     *
     * Workers are implemented as espp::Task instances. Jobs are queued into one of
     * four priority bands (QosBand::Critical/High/Normal/Low) and consumed in FIFO
     * order within a band, with more urgent (lower-index) bands always drained
     * first. Submitting without a band uses QosBand::Normal, which preserves the
     * original single-FIFO-queue behavior exactly. The queue can be optionally
     * bounded (Config::max_queue_size bounds the TOTAL across all bands); when
     * full, new submissions are either rejected immediately or blocked until space
     * becomes available, depending on the configuration.
     *
     * **Aging (starvation guard).** With strict band priority a continuous stream
     * of urgent jobs could starve less urgent bands forever. To prevent this, when
     * a worker looks for work it first promotes the front entry of any band whose
     * wait time exceeds Config::aging_threshold up one band (to the back of the
     * next more-urgent band, with its aging clock restarted). Aging is
     * deliberately approximate: only band fronts are examined (O(bands) per pop,
     * no full-queue scans), and because bands are FIFO this is sufficient - the
     * front is always the longest-waiting entry of its band. aging_threshold is
     * an ELIGIBILITY interval, not an at-most wait bound: promotion is evaluated
     * only when a worker next dequeues work, so a hop can happen arbitrarily
     * later than the threshold if every worker is stuck in a long in-flight job,
     * and after promotion the entry still waits behind the destination band's
     * backlog at that moment. What IS guaranteed: since promoted entries enter
     * ahead of all later arrivals, every queued entry makes progress toward
     * Critical under any sustained load, so nothing starves. Set aging_threshold
     * to 0 for strict (starvation-permitting) band priority.
     *
     * **Worker bands (True OS preemption, opt-in).** By default all
     * Config::worker_count workers are identical and service every band. Setting
     * any element of Config::band_worker_counts non-zero switches to per-band
     * workers instead: band_worker_counts[k] workers are created for band k, each
     * running at the espp::Task priority Config::band_task_priorities[k] (a
     * FreeRTOS priority on ESP; mapped to a SCHED_FIFO real-time priority on
     * Linux/macOS - see espp::Task::BaseConfig::priority). A band-k worker
     * services bands 0..k, i.e. its own band and every MORE urgent band. This
     * means a Critical job can be picked up by any worker, while a band-k worker
     * never runs work less urgent than band k - with one exception: the deepest
     * (least urgent) configured band's workers service EVERY band, so that no
     * band is unreachable when the configuration has no Low-band worker (see
     * Config::band_worker_counts). The latency guarantee this buys:
     * because every worker drains band 0 first and the band-0 workers run at the
     * highest OS priority, a newly arrived Critical job - WHEN the Critical queue
     * is otherwise empty - waits at most the remaining duration of one
     * already-running job before a high-OS-priority worker picks it up (and on a
     * preemptive OS - e.g. FreeRTOS or Linux PREEMPT_RT with granted RT
     * scheduling - that worker preempts lower-priority ones the moment it becomes
     * runnable). With a Critical backlog the new job additionally waits behind
     * the earlier Critical jobs, which drain FIFO across all workers first.
     *
     * \\section thread_pool_ex1 Lifecycle: start / stop / is_running / worker_count
     * \\snippet thread_pool_example.cpp lifecycle example
     * \\section thread_pool_ex2 Submit Jobs
     * \\snippet thread_pool_example.cpp submit example
     * \\section thread_pool_ex3 try_submit - Non-Blocking Rejection When Full
     * \\snippet thread_pool_example.cpp try_submit example
     * \\section thread_pool_ex4 Blocking Submit When Full
     * \\snippet thread_pool_example.cpp blocking submit example
     * \\section thread_pool_ex5 Submit Rejected After stop()
     * \\snippet thread_pool_example.cpp submit after stop example
     * \\section thread_pool_ex6 Concurrent start / stop
     * \\snippet thread_pool_example.cpp concurrent lifecycle example
     * \\section thread_pool_ex7 Concurrent submit and try_submit
     * \\snippet thread_pool_example.cpp concurrent submit example
     * \\section thread_pool_ex8 Chained Pools
     * \\snippet thread_pool_example.cpp chained pools example
     * \\section thread_pool_ex9 Self-Submit
     * \\snippet thread_pool_example.cpp self-submit example
     * \\section thread_pool_ex10 Priority Bands
     * \\snippet thread_pool_example.cpp priority bands example
    """
    class Stats:
        """
        / @brief Snapshot of pool activity counters.
        """
        def __init__(self, submitted: typing.SupportsInt | typing.SupportsIndex = 0, executed: typing.SupportsInt | typing.SupportsIndex = 0, rejected: typing.SupportsInt | typing.SupportsIndex = 0) -> None:
            ...
        @property
        def band_aged(self) -> typing.Annotated[list[int], "FixedSize(4)"]:
            """
            /< Aging promotions OUT of each band (an entry moved from band i to band i-1).
            """
        @band_aged.setter
        def band_aged(self, arg0: typing.Annotated[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], "FixedSize(4)"]) -> None:
            ...
        @property
        def band_executed(self) -> typing.Annotated[list[int], "FixedSize(4)"]:
            """
            /< Jobs executed per band (by the band they were popped from, i.e. after any aging promotions).
            """
        @band_executed.setter
        def band_executed(self, arg0: typing.Annotated[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], "FixedSize(4)"]) -> None:
            ...
        @property
        def band_rejected(self) -> typing.Annotated[list[int], "FixedSize(4)"]:
            """
            /< Jobs rejected per band (by the band they were submitted to; on stop(), dropped queued jobs count against the band they were queued in).
            """
        @band_rejected.setter
        def band_rejected(self, arg0: typing.Annotated[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], "FixedSize(4)"]) -> None:
            ...
        @property
        def band_submitted(self) -> typing.Annotated[list[int], "FixedSize(4)"]:
            """
            /< Jobs accepted per band (by the band they were submitted to).
            """
        @band_submitted.setter
        def band_submitted(self, arg0: typing.Annotated[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], "FixedSize(4)"]) -> None:
            ...
        @property
        def executed(self) -> int:
            """
            /< Total jobs executed (counted when a worker begins executing the job, so a job's own side effects always observe it).
            """
        @executed.setter
        def executed(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def rejected(self) -> int:
            """
            /< Total jobs rejected (invalid job, stopped/stopping, or queue full) or dropped (due to stop, the enqueued jobs were dropped).
            """
        @rejected.setter
        def rejected(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def submitted(self) -> int:
            """
            /< Total jobs accepted into the queue.
            """
        @submitted.setter
        def submitted(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    class Config:
        """
        / @brief Configuration parameters for constructing a ThreadPool.
        """
        worker_task_config: Task.BaseConfig
        def __init__(self, worker_count: typing.SupportsInt | typing.SupportsIndex = 1, max_queue_size: typing.SupportsInt | typing.SupportsIndex = 0, auto_start: bool = True, block_on_submit_when_full: bool = False, aging_threshold: datetime.timedelta = ..., band_worker_counts: typing.Annotated[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], "FixedSize(4)"] = [0, 0, 0, 0], band_task_priorities: typing.Annotated[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], "FixedSize(4)"] = [10, 7, 5, 1], band_workers_realtime: bool = False, worker_task_config: Task.BaseConfig = ..., log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def aging_threshold(self) -> datetime.timedelta:
            """
            /< Starvation guard: a queued job whose wait exceeds this is promoted up one band (approximate, front-of-band only - see the class docs). 0 disables aging (strict band priority).
            """
        @aging_threshold.setter
        def aging_threshold(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def auto_start(self) -> bool:
            """
            /< Start workers immediately on construction.
            """
        @auto_start.setter
        def auto_start(self, arg0: bool) -> None:
            ...
        @property
        def band_task_priorities(self) -> typing.Annotated[list[int], "FixedSize(4)"]:
            """
            /< espp::Task priorities for per-band workers (only used when band_worker_counts is set). Defaults descend from Critical to Low. On ESP these are FreeRTOS priorities and are always applied; on host platforms (Linux/macOS) they map to SCHED_FIFO real-time priorities (see espp::Task::BaseConfig::priority) and are only applied when band_workers_realtime is set.
            """
        @band_task_priorities.setter
        def band_task_priorities(self, arg0: typing.Annotated[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], "FixedSize(4)"]) -> None:
            ...
        @property
        def band_worker_counts(self) -> typing.Annotated[list[int], "FixedSize(4)"]:
            """
            /< Opt-in per-band worker counts (index = QosBand). All zero (the default) = disabled: worker_count identical workers service all bands. When any element is non-zero, band k gets band_worker_counts[k] workers at band_task_priorities[k], each servicing bands 0..k. The deepest configured band's workers service ALL bands (with a warning if that band is not Low), so every band is always reachable even with aging_threshold == 0.
            """
        @band_worker_counts.setter
        def band_worker_counts(self, arg0: typing.Annotated[collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex], "FixedSize(4)"]) -> None:
            ...
        @property
        def band_workers_realtime(self) -> bool:
            """
            /< Opt-in for OS real-time scheduling of per-band workers on HOST platforms (sets espp::Task::BaseConfig::host_realtime on each worker). When False (the default), host per-band workers run at default (non-realtime) scheduling: band ordering is still honored at the queue level (workers pop the most urgent band first), but the OS scheduler does not preempt in favor of the more urgent bands' workers. When True, band_task_priorities are applied as SCHED_FIFO real-time priorities. @warning SCHED_FIFO workers can starve the rest of the system if a job spins; on Linux this additionally requires CAP_SYS_NICE or an RLIMIT_RTPRIO allowance (e.g. under PREEMPT_RT), otherwise the Task falls back to default scheduling with a one-time warning. Ignored on ESP, where FreeRTOS priorities are always applied.
            """
        @band_workers_realtime.setter
        def band_workers_realtime(self, arg0: bool) -> None:
            ...
        @property
        def block_on_submit_when_full(self) -> bool:
            """
            /< If True, submit() blocks when the queue is full instead of rejecting.
            """
        @block_on_submit_when_full.setter
        def block_on_submit_when_full(self, arg0: bool) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Logger verbosity level.
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def max_queue_size(self) -> int:
            """
            /< Maximum pending jobs TOTAL across all bands (0 = unbounded).
            """
        @max_queue_size.setter
        def max_queue_size(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def worker_count(self) -> int:
            """
            /< Number of worker threads to spawn (ignored when band_worker_counts is set - see below).
            """
        @worker_count.setter
        def worker_count(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    k_num_bands: typing.ClassVar[int] = 4
    """
    / @brief Number of priority bands (see espp::QosBand).
    """
    def __init__(self, arg0: ThreadPool.Config) -> None:
        ...
    def is_running(self) -> bool:
        """
        / @brief Query whether the pool is currently running.
        / @return True if workers are active, False otherwise.
        """
    def queue_size(self) -> int:
        """
        / @brief Return the number of jobs currently waiting in the queue (all bands).
        / @return Pending job count.
        """
    def start(self) -> bool:
        """
        / @brief Start all worker threads.
        / @return True if all workers were successfully started, False otherwise.
        / @note No-op if the pool is already running and return True immediately.
        / @note If any workers could not be started, the pool will roll back to the stopped state.
        """
    def stats(self) -> ThreadPool.Stats:
        """
        / @brief Return a snapshot of the pool's activity counters.
        / @return Stats struct with total and per-band submitted / executed / rejected / aged counts.
        """
    def stop(self) -> None:
        """
        / @brief Stop all worker threads and reject further submissions.
        / @note Blocks until every worker has exited; queued jobs may not be executed.
        """
    @typing.overload
    def submit(self, job: collections.abc.Callable[[], None]) -> bool:
        """
        / @brief Submit a job at QosBand::Normal, optionally blocking when the queue is full.
        /
        / Blocks if Config::block_on_submit_when_full is True and the queue has
        / reached its capacity limit. Otherwise behaves identically to try_submit().
        / @param job Callable to enqueue; moved into the queue on acceptance.
        / @return True if the job was accepted, False if it was rejected.
        """
    @typing.overload
    def submit(self, job: collections.abc.Callable[[], None], band: QosBand) -> bool:
        """
        / @brief Submit a job at the given priority band, optionally blocking when the queue is full.
        /
        / Blocks if Config::block_on_submit_when_full is True and the queue has
        / reached its capacity limit. Otherwise behaves identically to try_submit().
        / @param job Callable to enqueue; moved into the queue on acceptance.
        / @param band Priority band to enqueue the job at (see espp::QosBand).
        / @return True if the job was accepted, False if it was rejected.
        """
    @typing.overload
    def try_submit(self, job: collections.abc.Callable[[], None]) -> bool:
        """
        / @brief Attempt to submit a job at QosBand::Normal without blocking.
        /
        / Returns immediately with False when the queue is full.
        / @param job Callable to enqueue; moved into the queue on acceptance.
        / @return True if the job was accepted, False if it was rejected.
        """
    @typing.overload
    def try_submit(self, job: collections.abc.Callable[[], None], band: QosBand) -> bool:
        """
        / @brief Attempt to submit a job at the given priority band without blocking.
        /
        / Returns immediately with False when the queue is full.
        / @param job Callable to enqueue; moved into the queue on acceptance.
        / @param band Priority band to enqueue the job at (see espp::QosBand).
        / @return True if the job was accepted, False if it was rejected.
        """
    def worker_count(self) -> int:
        """
        / @brief Return the number of worker threads in the pool.
        / @return Worker thread count.
        """
class Joystick:
    """
    *
     *  @brief 2-axis Joystick with axis mapping / calibration.
     *
     * \\section joystick_ex1 Basic Circular and Rectangular Joystick Example
     * \\snippet joystick_example.cpp circular joystick example
     * \\section joystick_ex2 ADC Joystick Example
     * \\snippet joystick_example.cpp adc joystick example
    """
    class Type:
        """
        *
           * @brief Type of the joystick.
           * @note When using a Type::CIRCULAR joystick, it's recommended to set the
           *       individual x/y calibration deadzones to be 0 and to only use the
           *       deadzone_radius field to set the deadzone around the center.
        
        
        Members:
        
          rectangular : /< The default type of joystick. Uses the rangemappers for
        
          circular : /< The joystick is configured to have a circular output. This
        """
        __members__: typing.ClassVar[dict[str, Joystick.Type]]
        circular: typing.ClassVar[Joystick.Type]
        rectangular: typing.ClassVar[Joystick.Type]
        @typing.overload
        def __eq__(self, other: Joystick.Type) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: Joystick.Type) -> bool:
            ...
        @typing.overload
        def __ge__(self, other: typing.Any) -> None:
            ...
        def __getstate__(self) -> int:
            ...
        @typing.overload
        def __gt__(self, other: Joystick.Type) -> bool:
            ...
        @typing.overload
        def __gt__(self, other: typing.Any) -> None:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __le__(self, other: Joystick.Type) -> bool:
            ...
        @typing.overload
        def __le__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __lt__(self, other: Joystick.Type) -> bool:
            ...
        @typing.overload
        def __lt__(self, other: typing.Any) -> None:
            ...
        @typing.overload
        def __ne__(self, other: Joystick.Type) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class Config:
        """
        *
           *  @brief Configuration structure for the joystick.
        """
        def __init__(self, x_calibration: RangeMapper_float.Config = ..., y_calibration: RangeMapper_float.Config = ..., type: Joystick.Type = Joystick.Type.rectangular, center_deadzone_radius: typing.SupportsFloat | typing.SupportsIndex = 0.0, range_deadzone: typing.SupportsFloat | typing.SupportsIndex = 0.0, get_values: collections.abc.Callable[[float, float], bool] | None = None, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def center_deadzone_radius(self) -> float:
            """
            *< The radius of the unit circle's deadzone [0, 1.0] around the center, only used when the joystick is configured as Type::CIRCULAR.
            """
        @center_deadzone_radius.setter
        def center_deadzone_radius(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def get_values(self) -> collections.abc.Callable[[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], bool] | None:
            """
            *< Function to retrieve the latest unmapped joystick values. Required if you want to use update(), unused if you call update(float raw_x, float raw_y).
            """
        @get_values.setter
        def get_values(self, arg0: collections.abc.Callable[[float, float], bool] | None) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            *< Verbosity for the Joystick logger_.
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def range_deadzone(self) -> float:
            """
            *< The deadzone around the edge of the unit circle, only used when the joystick is configured as Type::CIRCULAR. This scales the output so that the output appears to have magnitude 1 (meaning it appears to be on the edge of the unit circle) when the joystick value magnitude is within the range [1-range_deadzone, 1].
            """
        @range_deadzone.setter
        def range_deadzone(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def type(self) -> Joystick.Type:
            """
            *< The type of the joystick. See Type enum for more information.
            """
        @type.setter
        def type(self, arg0: Joystick.Type) -> None:
            ...
        @property
        def x_calibration(self) -> RangeMapper_float.Config:
            """
            *< Configuration for the x axis.
            """
        @x_calibration.setter
        def x_calibration(self, arg0: RangeMapper_float.Config) -> None:
            ...
        @property
        def y_calibration(self) -> RangeMapper_float.Config:
            """
            *< Configuration for the y axis.
            """
        @y_calibration.setter
        def y_calibration(self, arg0: RangeMapper_float.Config) -> None:
            ...
    def __init__(self, arg0: Joystick.Config) -> None:
        ...
    def center_deadzone_radius(self) -> float:
        """
        *
           * @brief Get the center deadzone radius.
           * @return The center deadzone radius.
        """
    def position(self) -> Vector2d_float:
        """
        *
           * @brief Get the most recently updated calibrated position.
           * @return The most recent position (from when update() was last called).
           * @note The returned reference is valid as long as the Joystick object is alive.
        """
    def range_deadzone(self) -> float:
        """
        *
           * @brief Get the range deadzone.
           * @return The range deadzone.
        """
    def raw(self) -> Vector2d_float:
        """
        *
           * @brief Get the most recently updated raw / uncalibrated readings. This
           *        function is useful for externally performing a calibration routine
           *        and creating updated calibration / mapper configuration
           *        structures.
           * @return The most recent raw measurements (from when update() was last
           *         called).
           * @note The returned reference is valid as long as the Joystick object is alive.
        """
    def set_calibration(self, x_calibration: RangeMapper_float.Config, y_calibration: RangeMapper_float.Config, center_deadzone_radius: typing.SupportsFloat | typing.SupportsIndex = 0, range_deadzone: typing.SupportsFloat | typing.SupportsIndex = 0) -> None:
        """
        *
           * @brief Update the x and y axis mapping.
           * @param x_calibration New x-axis range mapping configuration to use.
           * @param y_calibration New y-axis range mapping configuration to use.
           * @param center_deadzone_radius The radius of the unit circle's deadzone [0,
           *        1.0] around the center, only used when the joystick is configured
           *        as Type::CIRCULAR.
           *  @param range_deadzone Optional deadzone around the edge of the unit circle
           *         when \\p type is Type::CIRCULAR. This scales the output so that the
           *         output appears to have magnitude 1 (meaning it appears to be on the
           *         edge of the unit circle) if the magnitude of the mapped position
           *         vector is greater than 1-range_deadzone. Example: if the range
           *         deadzone is 0.1, then the output will be scaled so that the
           *         magnitude of the output is 1 if the magnitude of the mapped
           *         position vector is greater than 0.9.
           * @note If the Joystick is Type::CIRCULAR, the actual calibrations that are
           *       saved into the joystick will have 0 deadzone around the center and range values,
           *       so that center and range deadzones are actually applied on the vector value.
           * @sa set_center_deadzone_radius
           * @sa set_range_deadzone
        """
    def set_center_deadzone_radius(self, radius: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Sets the center deadzone radius.
           * @note Radius is only applied when \\p deadzone is Deadzone::CIRCULAR.
           * @param radius Optional radius parameter used when \\p deadzone is
           *        Deadzone::CIRCULAR. When the magnitude of the joystick's mapped
           *        position vector is less than this value, the vector is set to
           *        (0,0).
        """
    def set_range_deadzone(self, range_deadzone: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Sets the range deadzone.
           * @note Range deadzone is only applied when \\p deadzone is Deadzone::CIRCULAR.
           * @param range_deadzone Optional deadzone around the edge of the unit circle
           *        when \\p deadzone is Deadzone::CIRCULAR. This scales the output so
           *        that the output appears to have magnitude 1 (meaning it appears to
           *        be on the edge of the unit circle) if the magnitude of the mapped
           *        position vector is greater than 1-range_deadzone. Example: if the
           *        range deadzone is 0.1, then the output will be scaled so that the
           *        magnitude of the output is 1 if the magnitude of the mapped position
           *        vector is greater than 0.9.
        """
    def set_type(self, type: Joystick.Type, radius: typing.SupportsFloat | typing.SupportsIndex = 0, range_deadzone: typing.SupportsFloat | typing.SupportsIndex = 0) -> None:
        """
        *
           *  @brief Set the type of the joystick.
           *  @param type The Type of the joystick.
           *  @param radius Optional radius parameter used when \\p type is
           *         Type::CIRCULAR. When the magnitude of the joystick's mapped
           *         position vector is less than this value, the vector is set to
           *         (0,0).
           *  @param range_deadzone Optional deadzone around the edge of the unit circle
           *         when \\p type is Type::CIRCULAR. This scales the output so that the
           *         output appears to have magnitude 1 (meaning it appears to be on the
           *         edge of the unit circle) if the magnitude of the mapped position
           *         vector is greater than 1-range_deadzone. Example: if the range
           *         deadzone is 0.1, then the output will be scaled so that the
           *         magnitude of the output is 1 if the magnitude of the mapped
           *         position vector is greater than 0.9.
           *  @note If the Joystick is Type::CIRCULAR, the actual calibrations that are
           *        saved into the joystick will have 0 deadzone around the center value
           *        and range values, so that center and range deadzones are actually
           *        applied on the vector value instead of on the individual axes
           *        independently.
           *  @sa set_center_deadzone_radius
           *  @sa set_range_deadzone
           *  @sa set_calibration
        """
    def type(self) -> Joystick.Type:
        """
        *
           * @brief Get the type of the joystick.
           * @return The Type of the joystick.
        """
    @typing.overload
    def update(self) -> None:
        """
        *
           * @brief Read the raw values and use the calibration data to update the
           *        position.
           * @note Requires that the get_values_ function is set.
        """
    @typing.overload
    def update(self, raw_x: typing.SupportsFloat | typing.SupportsIndex, raw_y: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Update the joystick's position using the provided raw x and y
           *        values.
           * @param raw_x The raw x-axis value.
           * @param raw_y The raw y-axis value.
           * @note This function is useful when you have the raw values and don't want
           *       to use the get_values_ function.
        """
    def x(self) -> float:
        """
        *
           * @brief Get the most recently updated x axis calibrated position.
           * @return The most recent x-axis position (from when update() was last
           *         called).
        """
    def y(self) -> float:
        """
        *
           * @brief Get the most recently updated y axis calibrated position.
           * @return The most recent y-axis position (from when update() was last
           *         called).
        """
class MediaType:
    """
    / Describes a media type for RTSP tracks.
    
    Members:
    
      video : /< Video media (MJPEG, H264, etc.)
    
      audio : /< Audio media (PCM, Opus, AAC, etc.)
    """
    __members__: typing.ClassVar[dict[str, MediaType]]
    audio: typing.ClassVar[MediaType]
    video: typing.ClassVar[MediaType]
    @typing.overload
    def __eq__(self, other: MediaType) -> bool:
        ...
    @typing.overload
    def __eq__(self, other: typing.Any) -> bool:
        ...
    @typing.overload
    def __ge__(self, other: MediaType) -> bool:
        ...
    @typing.overload
    def __ge__(self, other: typing.Any) -> None:
        ...
    def __getstate__(self) -> int:
        ...
    @typing.overload
    def __gt__(self, other: MediaType) -> bool:
        ...
    @typing.overload
    def __gt__(self, other: typing.Any) -> None:
        ...
    def __hash__(self) -> int:
        ...
    def __index__(self) -> int:
        ...
    def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __int__(self) -> int:
        ...
    @typing.overload
    def __le__(self, other: MediaType) -> bool:
        ...
    @typing.overload
    def __le__(self, other: typing.Any) -> None:
        ...
    @typing.overload
    def __lt__(self, other: MediaType) -> bool:
        ...
    @typing.overload
    def __lt__(self, other: typing.Any) -> None:
        ...
    @typing.overload
    def __ne__(self, other: MediaType) -> bool:
        ...
    @typing.overload
    def __ne__(self, other: typing.Any) -> bool:
        ...
    def __repr__(self) -> str:
        ...
    def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
    def __str__(self) -> str:
        ...
    @property
    def name(self) -> str:
        ...
    @property
    def value(self) -> int:
        ...
class RtpPayloadChunk:
    """
    / Represents one RTP payload chunk ready to be wrapped in an RtpPacket.
    / Packetizers produce these; the server wraps them with RTP headers.
    """
    def __init__(self, data: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex] = [], marker: bool = False) -> None:
        ...
    @property
    def data(self) -> list[int]:
        """
        /< The payload data for this chunk
        """
    @data.setter
    def data(self, arg0: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex]) -> None:
        ...
    @property
    def marker(self) -> bool:
        """
        /< Set on last chunk of a frame/access unit
        """
    @marker.setter
    def marker(self, arg0: bool) -> None:
        ...
class RtpPacket:
    """
    / RtpPacket is a class to parse RTP packet.
    / It can be used to parse and serialize RTP packets.
    / The RTP header fields are stored in the class and can be modified.
    / The payload is stored in the packet_ vector and can be modified.
    """
    @typing.overload
    def __init__(self) -> None:
        """
        / Construct an empty RtpPacket.
        / The packet_ vector is empty and the header fields are set to 0.
        """
    @typing.overload
    def __init__(self, payload_size: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        / Construct an RtpPacket with a payload of size payload_size.
        / The packet_ vector is resized to RTP_HEADER_SIZE + payload_size.
        """
    @typing.overload
    def __init__(self, data: typing_extensions.Buffer) -> None:
        """
        / Construct an RtpPacket from a span of bytes.
        / Stores the bytes in the packet_ vector and parses the header.
        / @param data The span of bytes to parse.
        """
    def get_csrc_count(self) -> int:
        """
        / Get the CSRC count.
        / @return The CSRC count.
        """
    def get_data(self) -> typing_extensions.Buffer:
        """
        / Get a span view of the whole packet.
        / @note The span is valid as long as the packet_ vector is not modified.
        / @note If you manually build the packet_ vector, you should make sure that you
        /       call serialize() before calling this method.
        / @return A span of the whole packet.
        """
    def get_extension(self) -> bool:
        """
        / Get the extension flag.
        / @return The extension flag.
        """
    def get_marker(self) -> bool:
        """
        / Get the marker flag.
        / @return The marker flag.
        """
    def get_packet(self) -> list[int]:
        """
        / Get a reference to the packet_ vector.
        / @return A reference to the packet_ vector.
        """
    def get_padding(self) -> bool:
        """
        / Get the padding flag.
        / @return The padding flag.
        """
    def get_payload(self) -> typing_extensions.Buffer:
        """
        / Get a span of bytes of the payload.
        / @return A span of bytes of the payload.
        """
    def get_payload_type(self) -> int:
        """
        / Get the payload type.
        / @return The payload type.
        """
    def get_rtp_header(self) -> typing_extensions.Buffer:
        """
        / Get a span of bytes of the RTP header.
        / @return A span of bytes of the RTP header.
        """
    def get_rtp_header_size(self) -> int:
        """
        / Get the size of the RTP header.
        / @return The size of the RTP header.
        """
    def get_sequence_number(self) -> int:
        """
        / Get the sequence number.
        / @return The sequence number.
        """
    def get_ssrc(self) -> int:
        """
        / Get the SSRC.
        / @return The SSRC.
        """
    def get_timestamp(self) -> int:
        """
        / Get the timestamp.
        / @return The timestamp.
        """
    def get_version(self) -> int:
        """
        / Get the RTP version.
        / @return The RTP version.
        """
    def serialize(self) -> None:
        """
        / Serialize the RTP header.
        / @note This method should be called after modifying the RTP header fields.
        / @note This method does not serialize the payload. To set the payload, use
        /       set_payload().
        /       To get the payload, use get_payload().
        """
    def set_csrc_count(self, csrc_count: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        / Set the CSRC count.
        / @param csrc_count The CSRC count to set.
        """
    def set_extension(self, extension: bool) -> None:
        """
        / Set the extension flag.
        / @param extension The extension flag to set.
        """
    def set_marker(self, marker: bool) -> None:
        """
        / Set the marker flag.
        / @param marker The marker flag to set.
        """
    def set_padding(self, padding: bool) -> None:
        """
        / Set the padding flag.
        / @param padding The padding flag to set.
        """
    def set_payload(self, payload: typing_extensions.Buffer) -> None:
        """
        / Set the payload.
        / @param payload The payload to set.
        """
    def set_payload_type(self, payload_type: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        / Set the payload type.
        / @param payload_type The payload type to set.
        """
    def set_sequence_number(self, sequence_number: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        / Set the sequence number.
        / @param sequence_number The sequence number to set.
        """
    def set_ssrc(self, ssrc: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        / Set the SSRC.
        / @param ssrc The SSRC to set.
        """
    def set_timestamp(self, timestamp: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        / Set the timestamp.
        / @param timestamp The timestamp to set.
        """
    def set_version(self, version: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        / Set the RTP version.
        / @param version The RTP version to set.
        """
class RtpJpegPacket:
    """
    / RTP packet for JPEG video.
    / The RTP payload for JPEG is defined in RFC 2435.
    """
    @typing.overload
    def __init__(self, data: typing_extensions.Buffer) -> None:
        """
        / Construct an RTP packet from a buffer.
        / @param data The buffer containing the RTP packet.
        """
    @typing.overload
    def __init__(self, type_specific: typing.SupportsInt | typing.SupportsIndex, frag_type: typing.SupportsInt | typing.SupportsIndex, q: typing.SupportsInt | typing.SupportsIndex, width: typing.SupportsInt | typing.SupportsIndex, height: typing.SupportsInt | typing.SupportsIndex, q0: typing_extensions.Buffer, q1: typing_extensions.Buffer, scan_data: typing_extensions.Buffer) -> None:
        """
        / Construct an RTP packet from fields
        / @details This will construct a packet with quantization tables, so it
        /          can only be used for the first packet in a frame.
        / @param type_specific The type-specific field.
        / @param frag_type The fragment type field.
        / @param q The q field.
        / @param width The width field.
        / @param height The height field.
        / @param q0 The first quantization table.
        / @param q1 The second quantization table.
        / @param scan_data The scan data.
        """
    @typing.overload
    def __init__(self, type_specific: typing.SupportsInt | typing.SupportsIndex, offset: typing.SupportsInt | typing.SupportsIndex, frag_type: typing.SupportsInt | typing.SupportsIndex, q: typing.SupportsInt | typing.SupportsIndex, width: typing.SupportsInt | typing.SupportsIndex, height: typing.SupportsInt | typing.SupportsIndex, scan_data: typing_extensions.Buffer) -> None:
        """
        / Construct an RTP packet from fields
        / @details This will construct a packet without quantization tables, so it
        /          cannot be used for the first packet in a frame.
        / @param type_specific The type-specific field.
        / @param offset The offset field.
        / @param frag_type The fragment type field.
        / @param q The q field.
        / @param width The width field.
        / @param height The height field.
        / @param scan_data The scan data.
        """
    def get_height(self) -> int:
        """
        / Get the fragment type field.
        / @return The fragment type field.
        """
    def get_jpeg_data(self) -> typing_extensions.Buffer:
        """
        / Get the JPEG data.
        / The jpeg data is the payload minus the mjpeg header and quantization
        / tables.
        / @return The JPEG data.
        """
    def get_mjpeg_header(self) -> typing_extensions.Buffer:
        """
        / Get the mjepg header.
        / @return The mjepg header.
        """
    def get_num_q_tables(self) -> int:
        """
        / Get the number of quantization tables.
        / @note The quantization tables are optional. If they are present, the
        / number of quantization tables is always 2.
        / @note Only the first packet in a frame contains quantization tables.
        / @return The number of quantization tables.
        """
    def get_offset(self) -> int:
        """
        / Get the offset field.
        / @return The offset field.
        """
    def get_q(self) -> int:
        """
        / Get the fragment type field.
        / @return The fragment type field.
        """
    def get_q_table(self, index: typing.SupportsInt | typing.SupportsIndex) -> typing_extensions.Buffer:
        """
        / Get the quantization table at the specified index.
        / @param index The index of the quantization table.
        / @return The quantization table at the specified index.
        """
    def get_type_specific(self) -> int:
        """
        / Get the type-specific field.
        / @return The type-specific field.
        """
    def get_width(self) -> int:
        """
        / Get the fragment type field.
        / @return The fragment type field.
        """
    def has_q_tables(self) -> bool:
        """
        / Get whether the packet contains quantization tables.
        / @note The quantization tables are optional. If they are present, the
        / number of quantization tables is always 2.
        / @note This check is based on the value of the q field. If the q field
        /       is 128-256, the packet contains quantization tables.
        / @return Whether the packet contains quantization tables.
        """
    def set_q_table(self, index: typing.SupportsInt | typing.SupportsIndex, q_table: typing_extensions.Buffer) -> None:
        """
        / Set the quantization table at the specified index.
        / @param index The index of the quantization table.
        / @param q_table The quantization table to set.
        / @note This will not change the size of the packet. If the index is out of
        /       bounds, the quantization table will not be set.
        """
class JpegHeader:
    """
    / A class to generate a JPEG header for a given image size and quantization tables.
    / The header is generated once and then cached for future use.
    / The header is generated according to the JPEG standard and is compatible with
    / the ESP32 camera driver.
    """
    @typing.overload
    def __init__(self, width: typing.SupportsInt | typing.SupportsIndex, height: typing.SupportsInt | typing.SupportsIndex, q0_table: typing_extensions.Buffer, q1_table: typing_extensions.Buffer) -> None:
        """
        / Create a JPEG header for a given image size and quantization tables.
        / @param width The image width in pixels.
        / @param height The image height in pixels.
        / @param q0_table The quantization table for the Y channel.
        / @param q1_table The quantization table for the Cb and Cr channels.
        """
    @typing.overload
    def __init__(self, data: typing_extensions.Buffer) -> None:
        """
        / Create a JPEG header from a given JPEG header data.
        """
    def get_data(self) -> typing_extensions.Buffer:
        """
        / Get the JPEG header data.
        / @return The JPEG header data.
        """
    def get_height(self) -> int:
        """
        / Get the image height.
        / @return The image height in pixels.
        """
    def get_quantization_table(self, index: typing.SupportsInt | typing.SupportsIndex) -> typing_extensions.Buffer:
        """
        / Get the Quantization table at the index.
        / @param index The index of the quantization table.
        / @return The quantization table.
        """
    def get_width(self) -> int:
        """
        / Get the image width.
        / @return The image width in pixels.
        """
    def is_valid(self) -> bool:
        """
        / Returns whether this header parsed or serialized successfully.
        """
    def size(self) -> int:
        """
        / Get the size of the JPEG header data.
        / @return The size of the JPEG header data in bytes.
        / @note This is the size of the serialized JPEG header, not the image size.
        """
class JpegFrame:
    """
    / A class that represents a complete JPEG frame.
    /
    / This class is used to collect the JPEG scans that are received in RTP
    / packets and to serialize them into a complete JPEG frame.
    """
    @typing.overload
    def __init__(self, packet: RtpJpegPacket) -> None:
        """
        / Construct a JpegFrame from a RtpJpegPacket.
        /
        / This constructor will parse the header of the packet and add the JPEG
        / data to the frame.
        /
        / @param packet The packet to parse.
        """
    @typing.overload
    def __init__(self, data: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex]) -> None:
        """
        / Construct a JpegFrame from a vector of jpeg data.
        / @param data The vector containing the jpeg data.
        / @note The vector must contain the complete JPEG data, including the JPEG
        /       header and EOI marker.
        """
    @typing.overload
    def __init__(self, data: typing_extensions.Buffer) -> None:
        """
        / Construct a JpegFrame from a span of jpeg data.
        / @param data The span containing the jpeg data.
        / @note The span must contain the complete JPEG data, including the JPEG
        /       header and EOI marker.
        """
    @typing.overload
    def __init__(self, data: typing.SupportsInt | typing.SupportsIndex, size: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        / Construct a JpegFrame from buffer of jpeg data
        / @param data The buffer containing the jpeg data.
        / @param size The size of the buffer.
        """
    def add_scan(self, packet: RtpJpegPacket) -> None:
        """
        / Append a JPEG scan to the frame.
        / This will add the JPEG data to the frame.
        / @note If the packet contains the EOI marker, the frame will be
        /       finalized, and no further scans can be added.
        / @param packet The packet containing the scan to append.
        """
    def append(self, packet: RtpJpegPacket) -> None:
        """
        / Append a RtpJpegPacket to the frame.
        / This will add the JPEG data to the frame.
        / @param packet The packet containing the scan to append.
        """
    def get_data(self) -> typing_extensions.Buffer:
        """
        / Get the serialized data.
        / This will return the serialized data.
        / @return The serialized data.
        """
    def get_header(self) -> JpegHeader:
        """
        / Get a reference to the header.
        / @return A reference to the header.
        """
    def get_height(self) -> int:
        """
        / Get the height of the frame.
        / @return The height of the frame.
        """
    def get_scan_data(self) -> typing_extensions.Buffer:
        """
        / Get the scan data.
        / This will return the scan data.
        / @return The scan data.
        """
    def get_width(self) -> int:
        """
        / Get the width of the frame.
        / @return The width of the frame.
        """
    def is_complete(self) -> bool:
        """
        / Check if the frame is complete.
        / @return True if the frame is complete, False otherwise.
        """
class RtpDepacketizer:
    """
    / Abstract base class for reassembling media frames from incoming RTP packets.
    / Concrete depacketizers (e.g. MJPEG, H.264) override process_packet() to
    / accumulate payload data and invoke the frame callback when a complete frame
    / has been assembled.
    """
    class Config:
        """
        / Configuration for RtpDepacketizer.
        """
        def __init__(self, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Log verbosity level
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
    def process_packet(self, packet: RtpPacket) -> None:
        """
        / Process an incoming RTP packet, accumulating payload data.
        / When a complete frame is assembled the frame callback is invoked.
        / @param packet The RTP packet to process.
        """
    def set_frame_callback(self, cb: collections.abc.Callable[[list[int]], None]) -> None:
        """
        / Set the callback for completed frames.
        / @param cb The callback to invoke when a full frame is ready.
        """
class RtpPacketizer:
    """
    / Abstract base class for splitting media frames into RTP payload chunks.
    / Concrete packetizers (e.g. MJPEG, H.264) override the pure-virtual methods
    / to produce codec-specific payloads. The RTSP server wraps each returned
    / RtpPayloadChunk with an RTP header before sending.
    """
    class Config:
        """
        / Configuration for RtpPacketizer.
        """
        def __init__(self, max_payload_size: typing.SupportsInt | typing.SupportsIndex = 1400, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Log verbosity level
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def max_payload_size(self) -> int:
            """
            /< Maximum payload bytes per RTP packet
            """
        @max_payload_size.setter
        def max_payload_size(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    def get_clock_rate(self) -> int:
        """
        / Get the RTP clock rate for timestamp calculation.
        / @return The clock rate in Hz (e.g. 90000 for video, 8000 for audio).
        """
    def get_payload_type(self) -> int:
        """
        / Get the RTP payload type number for this codec.
        / @return The RTP payload type (e.g. 26 for MJPEG, 96 for dynamic).
        """
    def get_sdp_media_attributes(self) -> str:
        """
        / Generate the SDP media-level attributes for this codec.
        / @return A string containing SDP a= lines (without trailing CRLF).
        """
    def get_sdp_media_line(self) -> str:
        """
        / Generate the SDP m= line for this codec.
        / @return A string containing the SDP m= line (without trailing CRLF).
        """
    def packetize(self, frame_data: typing_extensions.Buffer) -> list[RtpPayloadChunk]:
        """
        / Packetize a complete media frame into RTP payload chunks.
        / @param frame_data The raw frame bytes to packetize.
        / @return A vector of RtpPayloadChunk ready to be wrapped in RTP packets.
        """
class GenericDepacketizer(RtpDepacketizer):
    """
    / A generic RTP depacketizer that reassembles media frames from incoming RTP
    / packets. It accumulates payload data until a packet with the marker bit set
    / is received, then delivers the complete frame via the frame callback. If a
    / packet arrives with a different RTP timestamp than the current accumulation
    / buffer, the old buffer is discarded and a new one is started.
    /
    / This is suitable for audio codecs (PCM, G.711, Opus, etc.) or any payload
    / format that uses simple marker-based framing.
    /
    / \\section generic_depacketizer_ex1 Example
    / \\snippet rtsp_example.cpp generic_depacketizer_test
    """
    class Config:
        """
        / Configuration for GenericDepacketizer.
        """
        def __init__(self, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Log verbosity level
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
    def __init__(self, arg0: GenericDepacketizer.Config) -> None:
        ...
    def process_packet(self, packet: RtpPacket) -> None:
        """
        / Process an incoming RTP packet.
        / Payload data is accumulated until a packet with the marker bit set is
        / received. At that point the assembled frame is delivered via the frame
        / callback and the buffer is reset.
        / @param packet The RTP packet to process.
        """
class GenericPacketizer(RtpPacketizer):
    """
    / A generic RTP packetizer suitable for audio codecs (PCM, G.711, Opus, etc.)
    / or any pre-formatted data that simply needs MTU-based chunking. It splits
    / frame data into chunks of at most max_payload_size bytes and marks the last
    / chunk with the RTP marker bit.
    /
    / \\section generic_packetizer_ex1 Example
    / \\snippet rtsp_example.cpp generic_packetizer_test
    """
    class Config:
        """
        / Configuration for GenericPacketizer.
        """
        def __init__(self, max_payload_size: typing.SupportsInt | typing.SupportsIndex = 1400, payload_type: typing.SupportsInt | typing.SupportsIndex = 96, clock_rate: typing.SupportsInt | typing.SupportsIndex = 48000, encoding_name: str = 'L16', channels: typing.SupportsInt | typing.SupportsIndex = 1, fmtp: str = '', media_type: MediaType = MediaType.audio, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def channels(self) -> int:
            """
            /< Number of audio channels
            """
        @channels.setter
        def channels(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def clock_rate(self) -> int:
            """
            /< Clock rate in Hz for RTP timestamps
            """
        @clock_rate.setter
        def clock_rate(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def encoding_name(self) -> str:
            """
            /< Encoding name for SDP rtpmap line
            """
        @encoding_name.setter
        def encoding_name(self, arg0: str) -> None:
            ...
        @property
        def fmtp(self) -> str:
            """
            /< Optional format parameters for SDP fmtp line
            """
        @fmtp.setter
        def fmtp(self, arg0: str) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Log verbosity level
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def max_payload_size(self) -> int:
            """
            /< Maximum payload bytes per RTP packet
            """
        @max_payload_size.setter
        def max_payload_size(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def media_type(self) -> MediaType:
            """
            /< Media type for the SDP m= line
            """
        @media_type.setter
        def media_type(self, arg0: MediaType) -> None:
            ...
        @property
        def payload_type(self) -> int:
            """
            /< RTP payload type number
            """
        @payload_type.setter
        def payload_type(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    def __init__(self, arg0: GenericPacketizer.Config) -> None:
        ...
    def get_clock_rate(self) -> int:
        """
        / Get the RTP clock rate.
        / @return The configured clock rate in Hz.
        """
    def get_payload_type(self) -> int:
        """
        / Get the RTP payload type number.
        / @return The configured RTP payload type.
        """
    def get_sdp_media_attributes(self) -> str:
        """
        / Generate the SDP media-level attribute lines for this codec.
        / Produces an a=rtpmap line and, if fmtp is non-empty, an a=fmtp line.
        / @return A string containing the SDP a= lines.
        """
    def get_sdp_media_line(self) -> str:
        """
        / Generate the SDP m= line for this codec.
        / @return A string such as "m=audio 0 RTP/AVP 96".
        """
    def packetize(self, frame_data: typing_extensions.Buffer) -> list[RtpPayloadChunk]:
        """
        / Split frame data into RTP payload chunks of at most max_payload_size.
        / The last (or only) chunk has its marker flag set.
        / @param frame_data The raw frame bytes to packetize.
        / @return A vector of RtpPayloadChunk ready to be wrapped in RTP packets.
        """
class H264Depacketizer(RtpDepacketizer):
    """
    / @brief RTP depacketizer for H.264 video per RFC 6184.
    /
    / Reassembles H.264 access units from incoming RTP packets. Supports:
    /   - <b>Single NAL unit</b> packets (NAL type 1-23)
    /   - <b>STAP-A</b> aggregation packets (NAL type 24)
    /   - <b>FU-A</b> fragmentation packets (NAL type 28)
    /
    / When the RTP marker bit is set, the accumulated NAL units are delivered
    / as one Annex B byte-stream (each NAL prefixed with 0x00 0x00 0x00 0x01)
    / via the frame callback set with set_frame_callback().
    /
    / \\section h264_depacketizer_ex1 Example
    / \\snippet rtsp_example.cpp h264_depacketizer_test
    """
    class Config:
        """
        / Configuration for the H264Depacketizer.
        """
        def __init__(self, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Log verbosity level
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
    def __init__(self, arg0: H264Depacketizer.Config) -> None:
        ...
    def process_packet(self, packet: RtpPacket) -> None:
        """
        / Process an incoming RTP packet containing H.264 payload.
        /
        / Handles single NAL, STAP-A, and FU-A packet types. NAL units are
        / buffered until the RTP marker bit indicates the end of an access unit,
        / at which point the complete Annex B frame is delivered via the callback.
        /
        / @param packet The RTP packet to process.
        """
class H264Packetizer(RtpPacketizer):
    """
    / @brief RTP packetizer for H.264 video per RFC 6184.
    /
    / Accepts H.264 access units in Annex B byte-stream format (NAL units
    / separated by 0x00000001 or 0x000001 start codes) and produces a sequence
    / of RTP payload chunks suitable for transmission.
    /
    / Supports two NAL-unit packetization strategies:
    /   - <b>Single NAL unit mode</b> - NAL fits within max_payload_size.
    /   - <b>FU-A fragmentation</b> - NAL exceeds max_payload_size (packetization_mode >= 1).
    /
    / @note This class does not manage RTP headers (sequence numbers, timestamps,
    /       SSRC). The caller wraps each returned chunk into an RtpPacket.
    /
    / \\section h264_packetizer_ex1 Example
    / \\snippet rtsp_example.cpp h264_packetizer_test
    """
    class Config:
        """
        / Configuration for the H264Packetizer.
        """
        def __init__(self, max_payload_size: typing.SupportsInt | typing.SupportsIndex = 1400, payload_type: typing.SupportsInt | typing.SupportsIndex = 96, profile_level_id: str = '', packetization_mode: typing.SupportsInt | typing.SupportsIndex = 1, sps: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex] = [], pps: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex] = [], log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Log verbosity level
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def max_payload_size(self) -> int:
            """
            /< Maximum payload bytes per RTP packet
            """
        @max_payload_size.setter
        def max_payload_size(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def packetization_mode(self) -> int:
            """
            /< 0 = single NAL only, 1 = non-interleaved (FU-A allowed).
            """
        @packetization_mode.setter
        def packetization_mode(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def payload_type(self) -> int:
            """
            /< Dynamic RTP payload type (typically 96-127).
            """
        @payload_type.setter
        def payload_type(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def pps(self) -> list[int]:
            """
            /< Picture Parameter Set raw bytes (without start code).
            """
        @pps.setter
        def pps(self, arg0: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex]) -> None:
            ...
        @property
        def profile_level_id(self) -> str:
            """
            /< H.264 profile-level-id hex string, e.g. "42C01E".
            """
        @profile_level_id.setter
        def profile_level_id(self, arg0: str) -> None:
            ...
        @property
        def sps(self) -> list[int]:
            """
            /< Sequence Parameter Set raw bytes (without start code).
            """
        @sps.setter
        def sps(self, arg0: collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex]) -> None:
            ...
    def __init__(self, arg0: H264Packetizer.Config) -> None:
        ...
    def get_clock_rate(self) -> int:
        """
        / Get the RTP clock rate for H.264 video.
        / @return 90000 (fixed for H.264).
        """
    def get_payload_type(self) -> int:
        """
        / Get the RTP payload type.
        / @return The dynamic payload type configured for H.264.
        """
    def get_sdp_media_attributes(self) -> str:
        """
        / Get the SDP attribute lines for H.264.
        / @return SDP a= lines (rtpmap and fmtp) without trailing CRLF.
        """
    def get_sdp_media_line(self) -> str:
        """
        / Get the SDP m= media line for H.264.
        / @return SDP m= line without trailing CRLF.
        """
    def packetize(self, frame_data: typing_extensions.Buffer) -> list[RtpPayloadChunk]:
        """
        / Packetize a complete H.264 access unit (Annex B format).
        /
        / The input may contain multiple NAL units separated by 3-byte or 4-byte
        / start codes. Each NAL is individually packetized (single NAL or FU-A).
        / The marker bit is set on the last chunk of the last NAL unit in the
        / access unit.
        /
        / @param frame_data Raw Annex B byte-stream of one access unit.
        / @return Vector of RTP payload chunks ready for transmission.
        """
    def packetize_nal(self, nal_data: typing_extensions.Buffer, is_last_nal: bool = True) -> list[RtpPayloadChunk]:
        """
        / Packetize a single pre-parsed NAL unit (no start code prefix).
        /
        / @param nal_data The raw NAL unit bytes (including NAL header byte).
        / @param is_last_nal If True, the marker bit is set on the last chunk.
        / @return Vector of RTP payload chunks for this NAL.
        """
    def set_sps_pps(self, sps: typing_extensions.Buffer, pps: typing_extensions.Buffer) -> None:
        """
        / Update the SPS and PPS used for SDP generation.
        / @param sps Sequence Parameter Set raw bytes.
        / @param pps Picture Parameter Set raw bytes.
        """
class MjpegDepacketizer(RtpDepacketizer):
    """
    / MJPEG depacketizer that reassembles JPEG frames from RTP packets.
    /
    / This class receives individual RTP packets containing RFC 2435 MJPEG
    / payloads, reassembles the scan data fragments, reconstructs the JPEG
    / header from the MJPEG header fields, and delivers complete JPEG frames
    / through callbacks.
    """
    class Config:
        """
        / Configuration for the MJPEG depacketizer.
        """
        def __init__(self, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Log verbosity level
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
    def __init__(self, arg0: MjpegDepacketizer.Config) -> None:
        ...
    def set_jpeg_frame_callback(self, cb: collections.abc.Callable[[JpegFrame], None]) -> None:
        """
        / Set callback for receiving complete JPEG frames.
        / @param cb Callback receiving a shared pointer to the completed JpegFrame.
        """
class MjpegPacketizer(RtpPacketizer):
    """
    / MJPEG packetizer that fragments JPEG frames into RFC 2435 RTP payloads.
    /
    / This class takes complete JPEG frames and produces RTP payload chunks
    / suitable for MJPEG streaming. Each chunk contains an RFC 2435 MJPEG
    / header, and the first chunk additionally includes quantization tables.
    """
    class Config:
        """
        / Configuration for the MJPEG packetizer.
        """
        def __init__(self, max_payload_size: typing.SupportsInt | typing.SupportsIndex = 1400, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< Log verbosity level
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def max_payload_size(self) -> int:
            """
            /< Maximum payload bytes per RTP packet
            """
        @max_payload_size.setter
        def max_payload_size(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    def __init__(self, arg0: MjpegPacketizer.Config) -> None:
        ...
    def get_clock_rate(self) -> int:
        """
        / Get the RTP clock rate for MJPEG.
        / @return 90000 Hz.
        """
    def get_payload_type(self) -> int:
        """
        / Get the RTP payload type for MJPEG.
        / @return 26 (static JPEG payload type).
        """
    def get_sdp_media_attributes(self) -> str:
        """
        / Get the SDP media attributes for MJPEG.
        / @return SDP rtpmap attribute string.
        """
    def get_sdp_media_line(self) -> str:
        """
        / Get the SDP media line for MJPEG.
        / @return SDP media description line.
        """
class RtcpPacket:
    """
    / @brief A class to represent a RTCP packet
    / @details This class is used to represent a RTCP packet.
    /          It is used as a base class for all RTCP packet types.
    / @note At the moment, this class is not used.
    """
    def __init__(self) -> None:
        """
        / @brief Constructor, default
        """
    def get_data(self) -> str:
        """
        / @brief Get the buffer of the packet
        / @return The buffer of the packet
        """
class RtspClient:
    """
    / A class for interacting with an RTSP server using RTP and RTCP over UDP
    /
    / This class is used to connect to an RTSP server and receive JPEG frames
    / over RTP. It uses the TCP socket to send RTSP requests and receive RTSP
    / responses. It uses the UDP socket to receive RTP and RTCP packets.
    /
    / The RTSP client is designed to be used with the RTSP server in the
    / [camera-streamer]https://github.com/esp-cpp/camera-streamer) project, but it
    / should work with any RTSP server that sends JPEG frames over RTP.
    /
    / \\section rtsp_client_ex1 RtspClient Example
    / \\snippet rtsp_example.cpp rtsp_client_example
    """
    class TrackInfo:
        """
        """
        control_path: str
        encoding_name: str
        media_type: str
        def __init__(self, track_id: typing.SupportsInt | typing.SupportsIndex = 0, payload_type: typing.SupportsInt | typing.SupportsIndex = 0, clock_rate: typing.SupportsInt | typing.SupportsIndex = 0, channels: typing.SupportsInt | typing.SupportsIndex = 1, media_type: str = '', encoding_name: str = '', control_path: str = '') -> None:
            ...
        @property
        def channels(self) -> int:
            ...
        @channels.setter
        def channels(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def clock_rate(self) -> int:
            ...
        @clock_rate.setter
        def clock_rate(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def payload_type(self) -> int:
            ...
        @payload_type.setter
        def payload_type(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def track_id(self) -> int:
            ...
        @track_id.setter
        def track_id(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    class Config:
        """
        / Configuration for the RTSP client
        """
        def __init__(self, server_address: str = '', rtsp_port: typing.SupportsInt | typing.SupportsIndex = 8554, path: str = '/mjpeg/1', on_frame: collections.abc.Callable[[int, list[int]], None] | None = None, on_jpeg_frame: collections.abc.Callable[[JpegFrame], None] | None = None, on_connection_lost: collections.abc.Callable[[], None] | None = None, log_level: Logger.Verbosity = Logger.Verbosity.info) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< The verbosity of the logger
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def on_connection_lost(self) -> collections.abc.Callable[[], None] | None:
            """
            / Called once if the client loses the server after playback starts.
            / This callback is intended for applications that want to stop playback
            / and re-enter service discovery or reconnect logic automatically.
            """
        @on_connection_lost.setter
        def on_connection_lost(self, arg0: collections.abc.Callable[[], None] | None) -> None:
            ...
        @property
        def on_frame(self) -> collections.abc.Callable[[typing.SupportsInt | typing.SupportsIndex, collections.abc.Sequence[typing.SupportsInt | typing.SupportsIndex]], None] | None:
            """
            / Generic frame callback for any codec (track_id, raw frame data)
            """
        @on_frame.setter
        def on_frame(self, arg0: collections.abc.Callable[[int, list[int]], None] | None) -> None:
            ...
        @property
        def on_jpeg_frame(self) -> collections.abc.Callable[[JpegFrame], None] | None:
            """
            / JPEG-specific frame callback (backward compatible).
            / If set and no depacketizer is registered for PT 26, an MjpegDepacketizer
            / is automatically created.
            """
        @on_jpeg_frame.setter
        def on_jpeg_frame(self, arg0: collections.abc.Callable[[JpegFrame], None] | None) -> None:
            ...
        @property
        def path(self) -> str:
            """
            /< The path to the RTSP stream on the server. Will be appended to the server address and port to form the full path of the form "rtsp://<server_address>:<rtsp_port><path>"
            """
        @path.setter
        def path(self, arg0: str) -> None:
            ...
        @property
        def rtsp_port(self) -> int:
            """
            /< The port of the RTSP server
            """
        @rtsp_port.setter
        def rtsp_port(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def server_address(self) -> str:
            """
            /< The server IP Address to connect to
            """
        @server_address.setter
        def server_address(self, arg0: str) -> None:
            ...
    def __init__(self, arg0: RtspClient.Config) -> None:
        ...
    def add_depacketizer(self, payload_type: typing.SupportsInt | typing.SupportsIndex, depacketizer: RtpDepacketizer) -> None:
        """
        / Register a depacketizer for a specific RTP payload type.
        / When RTP packets with this payload type are received, they are
        / dispatched to the registered depacketizer.
        / @param payload_type The RTP payload type (e.g., 26 for MJPEG, 96 for H264)
        / @param depacketizer The depacketizer to handle packets of this type
        """
    def connect(self, ec: Error) -> None:
        """
        / Connect to the RTSP server
        / Connects to the RTSP server and sends the OPTIONS request.
        / \\param ec The error code to set if an error occurs
        """
    def describe(self, ec: Error) -> None:
        """
        / Describe the RTSP stream
        / Sends the DESCRIBE request to the RTSP server and parses the response.
        / \\param ec The error code to set if an error occurs
        """
    def disconnect(self, ec: Error) -> None:
        """
        / Disconnect from the RTSP server
        / Disconnects from the RTSP server and sends the TEARDOWN request.
        / \\param ec The error code to set if an error occurs
        """
    def pause(self, ec: Error) -> None:
        """
        / Pause the RTSP stream
        / Sends the PAUSE request to the RTSP server and parses the response.
        / \\param ec The error code to set if an error occurs
        """
    def play(self, ec: Error) -> None:
        """
        / Play the RTSP stream
        / Sends the PLAY request to the RTSP server and parses the response.
        / \\param ec The error code to set if an error occurs
        """
    def send_request(self, method: str, path: str, extra_headers: collections.abc.Mapping[str, str], ec: Error) -> str:
        """
        / Send an RTSP request to the server
        / 
        ote This is a blocking call
        / 
        ote This will parse the response and set the session ID if it is
        /      present in the response. If the response is not a 200 OK, then
        /      an error code will be set and the response will be returned.
        /      If the response is a 200 OK, then the response will be returned
        /      and the error code will be set to success.
        / \\param method The method to use for connecting.
        /       Options are "OPTIONS", "DESCRIBE", "SETUP", "PLAY", and "TEARDOWN"
        / \\param path The path to the RTSP stream on the server.
        / \\param extra_headers Any extra headers to send with the request. These
        /      will be added to the request after the CSeq and Session headers. The
        /      key is the header name and the value is the header value. For example,
        /      {"Accept": "application/sdp"} will add "Accept: application/sdp" to the
        /      request. The "User-Agent" header will be added automatically. The
        /      "CSeq" and "Session" headers will be added automatically.
        /      The "Accept" header will be added automatically. The "Transport"
        /      header will be added automatically for the "SETUP" method. Defaults to
        /      an empty map.
        / \\param ec The error code to set if an error occurs
        / \\return The response from the server
        """
    @typing.overload
    def setup(self, ec: Error) -> None:
        """
        / Setup the RTSP stream
        / 
        ote Starts the RTP and RTCP threads.
        / Sends the SETUP request to the RTSP server and parses the response.
        / 
        ote The default ports are 5000 and 5001 for RTP and RTCP respectively.
        / 
        ote The default receive timeout is 5 seconds.
        / \\param ec The error code to set if an error occurs
        """
    @typing.overload
    def setup(self, rtp_port: typing.SupportsInt | typing.SupportsIndex, rtcp_port: typing.SupportsInt | typing.SupportsIndex, receive_timeout: datetime.timedelta, ec: Error) -> None:
        """
        / Setup the RTSP stream
        / Sends the SETUP request to the RTSP server and parses the response.
        / 
        ote Starts the RTP and RTCP threads.
        / \\param rtp_port The RTP client port
        / \\param rtcp_port The RTCP client port
        / \\param receive_timeout The timeout for receiving RTP and RTCP packets
        / \\param ec The error code to set if an error occurs
        """
    def teardown(self, ec: Error) -> None:
        """
        / Teardown the RTSP stream
        / Sends the TEARDOWN request to the RTSP server and parses the response.
        / \\param ec The error code to set if an error occurs
        """
    def tracks(self) -> list[RtspClient.TrackInfo]:
        """
        / Get the parsed SDP track descriptions from the most recent DESCRIBE call.
        / \\return The ordered set of discovered media tracks.
        """
class RtspServer:
    """
    / Class for streaming MJPEG data from a camera using RTSP + RTP
    / Starts a TCP socket to listen for RTSP connections, and then spawns off a
    / new RTSP session for each connection.
    / @see RtspSession
    / @note This class does not currently send RTCP packets
    /
    / \\section rtsp_server_ex1 RtspServer example
    / \\snippet rtsp_example.cpp rtsp_server_example
    """
    class Config:
        """
        / @brief Configuration for the RTSP server
        """
        def __init__(self, server_address: str = '', port: typing.SupportsInt | typing.SupportsIndex = 0, path: str = '', max_data_size: typing.SupportsInt | typing.SupportsIndex = 1000, log_level: Logger.Verbosity = Logger.Verbosity.warn, accept_task_stack_size_bytes: typing.SupportsInt | typing.SupportsIndex = 6144, session_task_stack_size_bytes: typing.SupportsInt | typing.SupportsIndex = 6144, control_task_stack_size_bytes: typing.SupportsInt | typing.SupportsIndex = 6144) -> None:
            ...
        @property
        def accept_task_stack_size_bytes(self) -> int:
            """
            /< RTSP accept-task stack size, in bytes
            """
        @accept_task_stack_size_bytes.setter
        def accept_task_stack_size_bytes(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def control_task_stack_size_bytes(self) -> int:
            """
            /< Per-session RTSP control-task stack size, in bytes
            """
        @control_task_stack_size_bytes.setter
        def control_task_stack_size_bytes(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< The log level for the RTSP server
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def max_data_size(self) -> int:
            """
            /< The maximum size of RTP packet data for the MJPEG stream. Frames will be broken up into multiple packets if they are larger than this. It seems that 1500 works well for sending, but is too large for the esp32 (camera-display) to receive properly.
            """
        @max_data_size.setter
        def max_data_size(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def path(self) -> str:
            """
            /< The path to the RTSP stream
            """
        @path.setter
        def path(self, arg0: str) -> None:
            ...
        @property
        def port(self) -> int:
            """
            /< The port to listen on
            """
        @port.setter
        def port(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def server_address(self) -> str:
            """
            /< The ip address of the server
            """
        @server_address.setter
        def server_address(self, arg0: str) -> None:
            ...
        @property
        def session_task_stack_size_bytes(self) -> int:
            """
            /< RTSP session-dispatch task stack size, in bytes
            """
        @session_task_stack_size_bytes.setter
        def session_task_stack_size_bytes(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    class TrackConfig:
        """
        / Configuration for a media track to be registered with the server
        """
        def __init__(self, track_id: typing.SupportsInt | typing.SupportsIndex = 0, packetizer: RtpPacketizer | None = None) -> None:
            ...
        @property
        def packetizer(self) -> RtpPacketizer:
            """
            /< Codec-specific packetizer
            """
        @packetizer.setter
        def packetizer(self, arg0: RtpPacketizer) -> None:
            ...
        @property
        def track_id(self) -> int:
            """
            /< Track identifier
            """
        @track_id.setter
        def track_id(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    def __init__(self, arg0: RtspServer.Config) -> None:
        ...
    def add_track(self, config: RtspServer.TrackConfig) -> None:
        """
        / @brief Register a media track with the server.
        / Each track has its own packetizer, SSRC, and sequence number.
        / @param config Track configuration including the packetizer.
        """
    def get_capture_cooldown(self) -> datetime.timedelta:
        """
        / @brief Returns how long capture should wait before queueing another frame.
        / @return Remaining RTP backpressure cooldown, or zero if sending may resume.
        """
    def get_recommended_capture_period(self) -> datetime.timedelta:
        """
        / @brief Returns the minimum recommended period between captured frames.
        / @return Recommended capture period based on recent RTP backpressure history.
        """
    def has_active_sessions(self) -> bool:
        """
        / @brief Returns True when at least one session is actively playing.
        / @return True if an active RTSP session is ready to receive RTP packets.
        """
    @typing.overload
    def send_frame(self, track_id: typing.SupportsInt | typing.SupportsIndex, frame_data: typing_extensions.Buffer) -> None:
        """
        / @brief Send a frame on a specific track.
        / The track's packetizer splits the frame into RTP payload chunks,
        / which are then wrapped with RTP headers and queued for delivery.
        / @note Overwrites any existing pending packets for this track.
        / @param track_id The track to send on.
        / @param frame_data Raw encoded frame data.
        """
    @typing.overload
    def send_frame(self, frame: JpegFrame) -> None:
        """
        / @brief Send a JPEG frame over the RTSP connection (backward compatible).
        / If no tracks have been added, lazily creates a default MJPEG track on
        / track 0. Uses the legacy RtpJpegPacket packetization to preserve the
        / exact wire format for existing MJPEG users.
        / @note Overwrites any existing frame that has not been sent.
        / @param frame The frame to send.
        """
    @typing.overload
    def send_frame(self, frame_data: typing_extensions.Buffer) -> None:
        """
        / @brief Send raw JPEG bytes over the default MJPEG track.
        / Uses the legacy MJPEG RTP packetization path without copying the frame
        / into an intermediate JpegFrame object.
        / @note Overwrites any existing frame that has not been sent.
        / @param frame_data Complete JPEG bytes, including header and EOI marker.
        """
    def set_session_log_level(self, log_level: Logger.Verbosity) -> None:
        """
        / @brief Sets the log level for the RTSP sessions created by this server
        / @note This does not affect the log level of the RTSP server itself
        / @note This does not change the log level of any sessions that have
        /       already been created
        / @param log_level The log level to set
        """
    def start(self, accept_timeout: datetime.timedelta = ...) -> bool:
        """
        / @brief Start the RTSP server
        / Starts the accept task, session task, and binds the RTSP socket
        / @param accept_timeout The timeout for accepting new connections
        / @return True if the server was started successfully, False otherwise
        """
    def stop(self) -> None:
        """
        / @brief Stop the FTP server
        / Stops the accept task, session task, and closes the RTSP socket
        """
class RtspSession:
    """
    / Class that reepresents an RTSP session, which is uniquely identified by a
    / session id and sends frame data over RTP and RTCP to the client
    """
    class Track:
        """
        / Represents one media track within an RTSP session
        """
        def __init__(self) -> None:
            ...
        @property
        def client_rtcp_port(self) -> int:
            """
            /< Client's RTCP port
            """
        @client_rtcp_port.setter
        def client_rtcp_port(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def client_rtp_port(self) -> int:
            """
            /< Client's RTP port
            """
        @client_rtp_port.setter
        def client_rtp_port(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def control_path(self) -> str:
            """
            /< Control path suffix (e.g., "trackID=0")
            """
        @control_path.setter
        def control_path(self, arg0: str) -> None:
            ...
        @property
        def rtcp_socket(self) -> UdpSocket:
            """
            /< RTCP socket for this track
            """
        @property
        def rtp_socket(self) -> UdpSocket:
            """
            /< RTP socket for this track
            """
        @property
        def setup_complete(self) -> bool:
            """
            /< Whether SETUP has been completed for this track
            """
        @setup_complete.setter
        def setup_complete(self, arg0: bool) -> None:
            ...
        @property
        def track_id(self) -> int:
            """
            /< Track identifier (matches trackID=N in SDP)
            """
        @track_id.setter
        def track_id(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    class Config:
        """
        / Configuration for the RTSP session
        """
        def __init__(self, server_address: str = '', rtsp_path: str = '', receive_timeout: datetime.timedelta = ..., control_task_stack_size_bytes: typing.SupportsInt | typing.SupportsIndex = 6144, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def control_task_stack_size_bytes(self) -> int:
            """
            /< RTSP control-task stack size, in bytes
            """
        @control_task_stack_size_bytes.setter
        def control_task_stack_size_bytes(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            /< The log level of the session
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def receive_timeout(self) -> datetime.timedelta:
            """
            /< The timeout for receiving data. Should be > 0.
            """
        @receive_timeout.setter
        def receive_timeout(self, arg0: datetime.timedelta) -> None:
            ...
        @property
        def rtsp_path(self) -> str:
            """
            /< The RTSP path of the session
            """
        @rtsp_path.setter
        def rtsp_path(self, arg0: str) -> None:
            ...
        @property
        def sdp_generator(self) -> collections.abc.Callable[[str, typing.SupportsInt | typing.SupportsIndex, str], str] | None:
            ...
        @sdp_generator.setter
        def sdp_generator(self, arg0: collections.abc.Callable[[str, int, str], str] | None) -> None:
            ...
        @property
        def server_address(self) -> str:
            """
            /< The address of the server
            """
        @server_address.setter
        def server_address(self, arg0: str) -> None:
            ...
    def __init__(self, arg0: TcpSocket, arg1: RtspSession.Config) -> None:
        ...
    def get_session_id(self) -> int:
        """
        / @brief Get the session id
        / @return The session id
        """
    def is_active(self) -> bool:
        """
        / Get whether the session is active
        / @return True if the session is active, False otherwise
        """
    def is_closed(self) -> bool:
        """
        / @brief Check if the session is closed
        / @return True if the session is closed, False otherwise
        """
    def is_connected(self) -> bool:
        """
        / Get whether the session is connected
        / @return True if the session is connected, False otherwise
        """
    def pause(self) -> None:
        """
        / Pause the session
        / This will cause the server to stop sending frames to the client
        / @note This does not stop the session, it just pauses it
        / @note This is useful for when the client is buffering
        """
    def play(self) -> None:
        """
        / Mark the session as active
        / This will cause the server to start sending frames to the client
        """
    @typing.overload
    def send_rtcp_packet(self, track_id: typing.SupportsInt | typing.SupportsIndex, packet: RtcpPacket) -> bool:
        """
        / Send an RTCP packet on a specific track
        / @param track_id The track to send on
        / @param packet The RTCP packet to send
        / @return True if the packet was sent successfully, False otherwise
        """
    @typing.overload
    def send_rtcp_packet(self, packet: RtcpPacket) -> bool:
        """
        / Send an RTCP packet to the client (backward compat - sends on default track 0)
        / @param packet The RTCP packet to send
        / @return True if the packet was sent successfully, False otherwise
        """
    @typing.overload
    def send_rtp_packet(self, track_id: typing.SupportsInt | typing.SupportsIndex, packet: RtpPacket) -> bool:
        """
        / Send an RTP packet on a specific track
        / @param track_id The track to send on
        / @param packet The RTP packet to send
        / @return True if the packet was sent successfully, False otherwise
        """
    @typing.overload
    def send_rtp_packet(self, track_id: typing.SupportsInt | typing.SupportsIndex, packet_data: typing_extensions.Buffer) -> bool:
        """
        / Send a serialized RTP packet on a specific track.
        / @param track_id The track to send on
        / @param packet_data Serialized RTP packet bytes
        / @return True if the packet was sent successfully, False otherwise
        """
    @typing.overload
    def send_rtp_packet(self, packet: RtpPacket) -> bool:
        """
        / Send an RTP packet to the client (backward compat - sends on default track 0)
        / @param packet The RTP packet to send
        / @return True if the packet was sent successfully, False otherwise
        """
    @typing.overload
    def send_rtp_packet(self, packet_data: typing_extensions.Buffer) -> bool:
        """
        / Send a serialized RTP packet to the client (default track 0).
        / @param packet_data Serialized RTP packet bytes
        / @return True if the packet was sent successfully, False otherwise
        """
    def teardown(self) -> None:
        """
        / Teardown the session
        / This will cause the server to stop sending frames to the client
        / and close the connection
        """
class LowpassFilter:
    """
    *
     *  @brief Lowpass infinite impulse response (IIR) filter.
    """
    class Config:
        """
        *
           *  @brief Configuration for the lowpass filter.
        """
        def __init__(self, normalized_cutoff_frequency: typing.SupportsFloat | typing.SupportsIndex = 0.0, q_factor: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        @property
        def normalized_cutoff_frequency(self) -> float:
            """
            *< Filter cutoff frequency in the range [0.0, 0.5] (normalizd to sample frequency, = 2 * f_cutoff / f_sample).
            """
        @normalized_cutoff_frequency.setter
        def normalized_cutoff_frequency(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def q_factor(self) -> float:
            """
            *< Quality (Q) factor of the filter. The higher the Q the better the filter.
            """
        @q_factor.setter
        def q_factor(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __call__(self, input: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        *
           * @brief Filter the signal sampled by input, updating internal state, and
           *        returning the filtered output.
           * @param input New sample of the input data.
           * @return Filtered output based on input and history.
        """
    def __init__(self) -> None:
        ...
    def configure(self, config: LowpassFilter.Config) -> None:
        """
        *
           * @brief Set the filter coefficients based on the config.
           * @param config Configuration struct.
        """
    def reset(self) -> None:
        """
        *
           * @brief Reset the filter state to zero.
        """
    @typing.overload
    def update(self, input: typing.SupportsFloat | typing.SupportsIndex, output: typing.SupportsFloat | typing.SupportsIndex, length: typing.SupportsInt | typing.SupportsIndex) -> None:
        """
        *
           * @brief Filter the input samples, updating internal state, and writing the
           *        filtered values to the data pointed to by output.
           * @param input Pointer to (floating point) array of new samples of the input data
           * @param output Pointer to (floating point) array which will be filled with
           *        the filtered input.
           * @param length Number of samples, should be >= length of input & output memory.
           * @note On ESP32, the input and output arrays must have
           *       __attribute__((aligned(16))) to ensure proper alignment for the ESP32
           *       DSP functions.
        """
    @typing.overload
    def update(self, input: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        *
           * @brief Filter the signal sampled by input, updating internal state, and
           *        returning the filtered output.
           * @param input New sample of the input data.
           * @return Filtered output based on input and history.
        """
class SimpleLowpassFilter:
    """
    *
     *  @brief Simple lowpass filter using a time constant and a stored value.
    """
    class Config:
        """
        *
           *  @brief Configuration for the lowpass filter.
        """
        def __init__(self, time_constant: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        @property
        def time_constant(self) -> float:
            """
            *< Time constant of the filter.
            """
        @time_constant.setter
        def time_constant(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __call__(self, input: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        *
           * @brief Filter the signal sampled by input, updating internal state, and
           *        returning the filtered output.
           * @param input New sample of the input data.
           * @return Filtered output based on input, time, and history.
        """
    def __init__(self) -> None:
        ...
    def get_time_constant(self) -> float:
        """
        *
           * @brief Get the time constant of the filter.
           * @return Time constant of the filter.
        """
    def reset(self) -> None:
        """
        *
           * @brief Reset the filter to its initial state.
        """
    def set_time_constant(self, time_constant: typing.SupportsFloat | typing.SupportsIndex) -> None:
        """
        *
           * @brief Set the time constant of the filter.
           * @param time_constant Time constant of the filter.
        """
    def update(self, input: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        *
           * @brief Filter the signal sampled by input, updating internal state, and
           *        returning the filtered output.
           * @param input New sample of the input data.
           * @return Filtered output based on input, time, and history.
        """
class RtpsParticipant:
    """
    RTPS/DDS participant (embeddedRTPS engine) for pub/sub interop with FastDDS and ROS 2.
    Payloads are CDR-encapsulated bytes (see the cdr component / struct.pack).
    For ROS 2 use topic 'rt/<name>' and type '<pkg>::msg::dds_::<Type>_'.
    """
    class Reliability:
        """
        Members:
        
          BEST_EFFORT
        
          RELIABLE
        """
        BEST_EFFORT: typing.ClassVar[RtpsParticipant.Reliability]
        RELIABLE: typing.ClassVar[RtpsParticipant.Reliability]
        __members__: typing.ClassVar[dict[str, RtpsParticipant.Reliability]]
        @typing.overload
        def __eq__(self, other: RtpsParticipant.Reliability) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        def __getstate__(self) -> int:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __ne__(self, other: RtpsParticipant.Reliability) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class Config:
        enable_dedicated_endpoint_ports: bool
        interface_address: str
        interface_netmask: str
        job_retry_task: Task.BaseConfig | None
        log_level: Logger.Verbosity
        metatraffic_band: QosBand
        on_publisher_matched: collections.abc.Callable
        on_subscriber_matched: collections.abc.Callable
        protocol_task: Task.BaseConfig | None
        reactor_task: Task.BaseConfig | None
        receive_worker_task: Task.BaseConfig | None
        reply_hold_task: Task.BaseConfig | None
        user_traffic_band: QosBand
        def __init__(self, interface_address: str = '', on_publisher_matched: typing.Any | None = None, on_subscriber_matched: typing.Any | None = None, log_level: Logger.Verbosity = Logger.Verbosity.warn, metatraffic_band: QosBand = QosBand.high, user_traffic_band: QosBand = QosBand.normal, enable_dedicated_endpoint_ports: bool = True, max_prioritized_endpoint_ports: typing.SupportsInt | typing.SupportsIndex = 4, interface_netmask: str = '', service_reply_match_timeout_ms: typing.SupportsInt | typing.SupportsIndex = 1000, receive_workers: typing.SupportsInt | typing.SupportsIndex = 0, receive_worker_task: Task.BaseConfig | None = None, reactor_task: Task.BaseConfig | None = None, job_retry_task: Task.BaseConfig | None = None, protocol_task: Task.BaseConfig | None = None, reply_hold_task: Task.BaseConfig | None = None, domain_id: typing.SupportsInt | typing.SupportsIndex | None = None) -> None:
            """
            interface_address: IPv4 address of the interface to use (empty: auto-detect).
            interface_netmask: its netmask ("255.255.128.0") or prefix length ("17"), which decides which of a multi-homed peer's locators is on our network; empty: the netmask of the interface that owns interface_address.
            service_reply_match_timeout_ms: how long a service reply is held for the requester's reply reader to be matched before it is written anyway (0: never held).
            receive_workers: the transport's receive worker tasks (0: the default, 2).
            receive_worker_task / reactor_task / job_retry_task / protocol_task / reply_hold_task: an espp.Task.BaseConfig for that task; None keeps the compile-time default (menuconfig RTPS -> Tasks). Stack size and core id take effect on ESP targets (the wheels run every task on the OS default stack, unpinned; a protocol_task stack below 4096 B is raised to 4096 with a warning there); priority applies on host only with host_realtime=True. reply_hold_task's name and host_realtime are ignored (the timer names its task and runs it at the OS default scheduling). The task configs are read back by value: to change one field, assign a whole espp.Task.BaseConfig.
            domain_id: DDS domain id (the ROS_DOMAIN_ID equivalent, 0..RtpsParticipant.max_domain_id(), which is 232); only participants on the same id discover each other. None: the build's default (RtpsParticipant.default_domain_id(), 0 in the wheels).
            """
        @property
        def domain_id(self) -> int | None:
            ...
        @domain_id.setter
        def domain_id(self, arg1: typing.SupportsInt | typing.SupportsIndex | None) -> None:
            ...
        @property
        def max_prioritized_endpoint_ports(self) -> int:
            ...
        @max_prioritized_endpoint_ports.setter
        def max_prioritized_endpoint_ports(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def receive_workers(self) -> int:
            ...
        @receive_workers.setter
        def receive_workers(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        @property
        def service_reply_match_timeout_ms(self) -> int:
            ...
        @service_reply_match_timeout_ms.setter
        def service_reply_match_timeout_ms(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    class ServiceClient:
        """
        Handle for calling a ROS 2-interoperable service.
        """
        def call(self, request: bytes, timeout: typing.SupportsFloat | typing.SupportsIndex = 5.0) -> typing.Any:
            """
            Blocking call (RMI). Returns the reply bytes, or None on timeout.
            """
        def call_async(self, request: bytes, on_reply: collections.abc.Callable, on_abandon: typing.Any | None = None) -> bool:
            """
            Async call (AMI): on_reply(bytes) is invoked when the reply arrives; on_abandon()
            (optional) exactly once when the request is given up on instead - pruned past
            request_timeout, or abandoned by stop() - and never after on_reply.
            """
        def call_future(self, request: bytes) -> typing.Any:
            """
            Async call (AMI): returns a concurrent.futures.Future for the reply bytes. The
            result is None if the request could not be queued, or was given up on without a
            reply (request_timeout, stop()). Use fut.result(timeout=...).
            """
        def pending_count(self) -> int:
            """
            Requests sent and not yet answered (expired ones, past request_timeout, are dropped first).
            """
        def server_count(self) -> int:
            """
            Number of servers matched right now (0 until discovery has run).
            """
        def wait_for_server(self, timeout: typing.SupportsFloat | typing.SupportsIndex = 5.0) -> bool:
            """
            Block until a server is matched (like rclpy's wait_for_service). A call made before that is refused, since its wire form is chosen from the matched servers. Returns False on timeout.
            """
    class ActionGoalHandle:
        """
        Server-side handle to a running goal (in the execute callback).
        """
        def abort(self, result: bytes) -> None:
            ...
        def canceled(self, result: bytes) -> None:
            """
            Terminate the goal CANCELED (in response to a cancel request).
            """
        def goal(self) -> bytes:
            ...
        def is_canceling(self) -> bool:
            ...
        def publish_feedback(self, feedback: bytes) -> None:
            ...
        def succeed(self, result: bytes) -> None:
            ...
    class ActionClient:
        """
        Handle for driving a ROS 2-interoperable action.
        """
        def cancel_goal(self, goal_id: bytes, on_response: typing.Any | None = None) -> bool:
            """
            Request cancellation of a goal by its id (from send_goal). on_response(return_code,
            goals_canceling) gets the server's verdict (action_msgs/srv/CancelGoal: 0 NONE,
            1 REJECTED, 2 UNKNOWN_GOAL_ID, 3 GOAL_TERMINATED).
            """
        def send_goal(self, goal: bytes, on_feedback: collections.abc.Callable, on_result: collections.abc.Callable) -> typing.Any:
            """
            Send a goal. on_feedback(bytes); on_result(status:int, bytes). Returns the goal id.
            """
        def server_count(self) -> int:
            """
            Number of action servers matched on all three services and on the feedback topic
            (0 until discovery has run).
            """
        def wait_for_server(self, timeout: typing.SupportsFloat | typing.SupportsIndex = 5.0) -> bool:
            """
            Block until an action server is matched (like rclpy_action's wait_for_server). A goal sent before that is refused. Returns False on timeout.
            """
    class NativeServiceClient:
        """
        Handle for a lean native (espp<->espp) service.
        """
        def call(self, request: bytes, timeout: typing.SupportsFloat | typing.SupportsIndex = 5.0) -> typing.Any:
            ...
        def call_async(self, request: bytes, on_reply: collections.abc.Callable, on_abandon: typing.Any | None = None) -> bool:
            """
            Async call: on_reply(bytes) when the reply arrives; on_abandon() (optional) exactly
            once when the request is given up on instead (request_timeout, stop()).
            """
        def call_future(self, request: bytes) -> typing.Any:
            """
            Async call (AMI): returns a concurrent.futures.Future for the reply bytes.
            """
        def pending_count(self) -> int:
            """
            Requests sent and not yet answered (expired ones, past request_timeout, are dropped first).
            """
    class NativeActionClient:
        """
        Handle for a lean native (espp<->espp) action.
        """
        def cancel_goal(self, goal_handle: typing.SupportsInt | typing.SupportsIndex) -> bool:
            ...
        def send_goal(self, goal: bytes, on_feedback: collections.abc.Callable, on_result: collections.abc.Callable, on_accepted: typing.Any | None = None) -> bool:
            ...
    class NativeGoalHandle:
        """
        Server-side handle to a running native goal.
        """
        def abort(self, result: bytes) -> None:
            ...
        def canceled(self, result: bytes) -> None:
            ...
        def goal(self) -> bytes:
            ...
        def goal_handle(self) -> int:
            ...
        def is_canceling(self) -> bool:
            ...
        def publish_feedback(self, feedback: bytes) -> None:
            ...
        def succeed(self, result: bytes) -> None:
            ...
    @staticmethod
    def default_domain_id() -> int:
        """
        The build's default domain id (0 in the wheels), used when Config.domain_id is None.
        """
    @staticmethod
    def max_domain_id() -> int:
        """
        The highest DDS domain id (232): start() refuses a Config.domain_id above it.
        """
    def __init__(self, config: RtpsParticipant.Config = ...) -> None:
        ...
    def add_action_client(self, action: str, type_name: str, band: QosBand = QosBand.normal, dscp: Dscp | None = None, request_timeout: typing.SupportsFloat | typing.SupportsIndex = 30.0) -> RtpsParticipant.ActionClient:
        """
        Add a ROS 2 action client. request_timeout (seconds; 0 or negative = never) bounds the
        send_goal and cancel_goal requests: a goal whose send_goal request is unanswered that
        long ends with on_result(6 ABORTED, b'') - the same as a rejection - reported when the
        client's pending table is next touched (the next send_goal / cancel_goal, or stop()),
        and an unanswered cancel_goal never calls on_response. The get_result request is never
        timed out: it waits for the whole goal, however long it runs. (The native action client
        has no such knob, see add_native_action_client.)
        """
    def add_action_server(self, action: str, type_name: str, on_goal: collections.abc.Callable, execute: collections.abc.Callable, band: QosBand = QosBand.normal, dscp: Dscp | None = None, max_goals_in_flight: typing.SupportsInt | typing.SupportsIndex = 8, execute_workers: typing.SupportsInt | typing.SupportsIndex = 1, execute_task: Task.BaseConfig | None = None, result_timeout: typing.SupportsFloat | typing.SupportsIndex = 60.0, unknown_goal_response: bytes = b'') -> bool:
        """
        Add a ROS 2 action server. on_goal(goal_bytes)->bool; execute(ActionGoalHandle), which
        runs on one of execute_workers tasks the server owns (0 counts as 1; goals beyond the
        workers wait in acceptance order). execute_task, an espp.Task.BaseConfig, configures
        those tasks; None means a 4 KB stack, priority 5 and a name derived from the action, and
        a BaseConfig you pass replaces all three (an empty name is still derived; a name you give
        gets the worker's index appended and is cut to 15 characters on ESP; stack size and core
        id take effect on ESP targets only, see Config). A goal beyond max_goals_in_flight
        (running or waiting; 0: unlimited) is rejected before on_goal. A finished goal stays
        known for result_timeout seconds (a late or repeated get_result is answered, a cancel
        gets GOAL_TERMINATED) and is retired when the next goal request comes in; 0 or negative
        retires it as soon as its result was delivered (a result nobody fetches then stays).
        unknown_goal_response is the complete CDR GetResult_Response (status UNKNOWN + a
        default Result) sent for a goal this server does not know; b'' sends status UNKNOWN
        with no result body, which only parses for an empty Result type. It must fit one DATA
        like every service reply (65391 bytes): bigger, the server is refused (False).
        """
    def add_native_action_client(self, action: str, type_name: str, band: QosBand = QosBand.normal, dscp: Dscp | None = None) -> RtpsParticipant.NativeActionClient:
        """
        Add a native action client. Its goal and cancel requests use the native service
        defaults (30 s, 64 pending): a send_goal request unanswered that long is dropped
        WITHOUT a callback (no on_result), unlike the ROS 2 action client; there is no
        request_timeout knob here.
        """
    def add_native_action_server(self, action: str, type_name: str, on_goal: collections.abc.Callable, execute: collections.abc.Callable, on_cancel: typing.Any | None = None, band: QosBand = QosBand.normal, dscp: Dscp | None = None, max_goals_in_flight: typing.SupportsInt | typing.SupportsIndex = 8, execute_workers: typing.SupportsInt | typing.SupportsIndex = 1, execute_task: Task.BaseConfig | None = None) -> bool:
        """
        Add a native action server. on_goal(goal_bytes)->bool; execute(NativeGoalHandle), which
        runs on one of execute_workers tasks the server owns (0 counts as 1), configured by
        execute_task as for add_action_server (stack size and core id take effect on ESP
        targets only); a goal beyond max_goals_in_flight (running or
        waiting; 0: unlimited) is rejected before on_goal; on_cancel(handle)->bool gates
        cancel requests. A native goal is forgotten when it terminates (its result goes out
        on the feedback topic), so there is no result_timeout here.
        """
    def add_native_service_client(self, service: str, type_name: str, band: QosBand = QosBand.normal, dscp: Dscp | None = None, request_timeout: typing.SupportsFloat | typing.SupportsIndex = 30.0, max_pending_requests: typing.SupportsInt | typing.SupportsIndex = 64) -> RtpsParticipant.NativeServiceClient:
        """
        Add a native service client. A request unanswered for request_timeout seconds is
        abandoned - call()/call_future() give None, on_abandon runs if given, on_reply never
        does (0 or negative = never) - checked when the client next sends, counts its pending
        requests, or stops; at most max_pending_requests wait at once (0 = unlimited), one
        more is refused.
        """
    def add_native_service_server(self, service: str, type_name: str, handler: collections.abc.Callable, band: QosBand = QosBand.normal, dscp: Dscp | None = None) -> bool:
        ...
    def add_reader(self, topic: str, type_name: str, reliable: bool = False, on_sample: typing.Any | None = None, band: QosBand = QosBand.normal, dscp: Dscp | None = None) -> bool:
        """
        Add a subscribing endpoint; on_sample receives each sample as bytes. A non-Normal
        band (or a dscp) requests a dedicated receive port (banded readers fall back to
        deferred banded dispatch when no dedicated port is available).
        """
    def add_service_client(self, service: str, type_name: str, band: QosBand = QosBand.normal, dscp: Dscp | None = None, request_timeout: typing.SupportsFloat | typing.SupportsIndex = 30.0, max_pending_requests: typing.SupportsInt | typing.SupportsIndex = 64) -> RtpsParticipant.ServiceClient:
        """
        Add a ROS 2 service client. A request unanswered for request_timeout seconds is
        abandoned - call()/call_future() give None, on_abandon runs if given, on_reply never
        does (0 or negative = never) - checked when the client next sends, counts its pending
        requests, or stops, so a reply landing between the expiry and that moment still runs
        on_reply; at most max_pending_requests wait at once (0 = unlimited).
        """
    def add_service_server(self, service: str, type_name: str, handler: collections.abc.Callable, band: QosBand = QosBand.normal, dscp: Dscp | None = None) -> bool:
        """
        Add a ROS 2 service server; handler(request_bytes) -> reply_bytes.
        """
    def add_writer(self, topic: str, type_name: str, reliable: bool = False, band: QosBand = QosBand.normal, dscp: Dscp | None = None) -> bool:
        """
        Add a publishing endpoint. A non-Normal band (or a dscp) requests a dedicated,
        band-scheduled (and DSCP-marked) unicast port for the writer (rationed).
        """
    def domain_id(self) -> int:
        """
        The DDS domain id this participant runs on: Config.domain_id, or the build's default when that is None.
        """
    def is_started(self) -> bool:
        ...
    def matched_readers(self, topic: str) -> int:
        """
        Remote readers matched to the writer on topic right now (0 without such a writer).
        """
    def matched_writers(self, topic: str) -> int:
        """
        Distinct remote writers matched to any local reader on topic right now (0 without
        such a reader; a writer matched to several readers on the topic counts once). A peer
        that deletes its publisher or leaves the domain drops out as soon as its dispose
        arrives, a silent peer when its lease runs out.
        """
    def publish(self, topic: str, data: bytes) -> bool:
        """
        Publish a CDR-encapsulated sample (bytes) on a topic added with add_writer().
        """
    def set_interface_address(self, address: str, netmask: str = '') -> bool:
        """
        Move the running participant to a new IPv4 address (a DHCP client given another
        lease), in place and with a new identity: peers drop the old one at once and
        discover the new one. Writers, readers, services and actions stay valid; client
        calls in flight fail at once. netmask as Config.interface_netmask. False when not
        started, the address is invalid, or called from a receive callback.
        """
    def start(self) -> bool:
        """
        Start the participant (transport + SPDP/SEDP discovery).
        """
    def stop(self) -> None:
        """
        Stop the participant and its discovery/transport threads.
        """
class SocketReactor:
    """
    A select()-based event loop that multiplexes many receiver sockets onto a thread pool, instead of one thread per socket.
    """
    INVALID_ID: typing.ClassVar[int] = 0
    """
    The id value returned by add_* on failure.
    """
    def __init__(self, worker_count: typing.SupportsInt | typing.SupportsIndex = 2, auto_start: bool = True, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
        ...
    def add_udp_receiver(self, socket: UdpSocket, port: typing.SupportsInt | typing.SupportsIndex, buffer_size: typing.SupportsInt | typing.SupportsIndex, callback: collections.abc.Callable, band: QosBand = QosBand.normal, dscp: Dscp | None = None) -> int:
        """
        Bind `socket` to `port` and receive on it via the reactor. `callback(data: bytes, sender) -> Optional[bytes]`; a returned bytes is sent back to the sender. `band` selects the espp.QosBand this socket's handlers are dispatched at; `dscp` (an espp.Dscp, e.g. Dscp.ef) optionally marks transmitted replies (IP_TOS, best-effort). Returns a registration id (0 == INVALID_ID on failure).
        """
    def is_running(self) -> bool:
        ...
    def num_registered(self) -> int:
        ...
    def remove(self, id: typing.SupportsInt | typing.SupportsIndex) -> bool:
        """
        Unregister a socket by the id returned from add_udp_receiver().
        """
    def start(self) -> bool:
        """
        Start the select() loop (and owned pool).
        """
    def stop(self) -> None:
        """
        Stop the loop and wait for in-flight handlers to finish.
        """
class OdriveStreamDeframer:
    """
    Stateful deframer for the fibre UART stream framing: feed received chunks to push() and get back complete, CRC-verified packets.
    """
    def __init__(self) -> None:
        ...
    def buffered(self) -> int:
        """
        Bytes currently buffered awaiting a complete frame.
        """
    def push(self, data: bytes) -> list[bytes]:
        """
        Append received stream bytes; returns the list of decoded packets.
        """
class OdriveNative:
    """
    Transport-agnostic server for the ODrive legacy native (Fibre endpoint) binary protocol. Register typed properties from dotted paths, then feed request packets to process_bytes() and send back whatever it returns (empty = no response expected).
    """
    def __init__(self, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
        ...
    def finalize(self) -> None:
        """
        Build (or rebuild) the JSON descriptor + CRC now (otherwise lazy).
        """
    def json(self) -> str:
        """
        The compact JSON endpoint descriptor (endpoint 0 blob).
        """
    def json_crc(self) -> int:
        """
        CRC-16 of the JSON descriptor (the canary for non-zero endpoints).
        """
    def process_bytes(self, data: bytes) -> bytes:
        """
        Process exactly one inbound request packet; returns the response packet bytes (empty when no response is expected / the packet is ignored).
        """
    def register_bool_property(self, path: str, getter: collections.abc.Callable, setter: typing.Any | None = None) -> None:
        ...
    def register_float_property(self, path: str, getter: collections.abc.Callable, setter: typing.Any | None = None) -> None:
        ...
    def register_int16_property(self, path: str, getter: collections.abc.Callable, setter: typing.Any | None = None) -> None:
        ...
    def register_int32_property(self, path: str, getter: collections.abc.Callable, setter: typing.Any | None = None) -> None:
        ...
    def register_int64_property(self, path: str, getter: collections.abc.Callable, setter: typing.Any | None = None) -> None:
        ...
    def register_int8_property(self, path: str, getter: collections.abc.Callable, setter: typing.Any | None = None) -> None:
        ...
    def register_uint16_property(self, path: str, getter: collections.abc.Callable, setter: typing.Any | None = None) -> None:
        ...
    def register_uint32_property(self, path: str, getter: collections.abc.Callable, setter: typing.Any | None = None) -> None:
        ...
    def register_uint64_property(self, path: str, getter: collections.abc.Callable, setter: typing.Any | None = None) -> None:
        ...
    def register_uint8_property(self, path: str, getter: collections.abc.Callable, setter: typing.Any | None = None) -> None:
        ...
class Dispatcher:
    """
    Routes framed messages from one byte stream to per-module handlers.
    """
    @staticmethod
    def module_of(frame: stream_frame.Frame) -> int:
        """
        The module id a frame routes to (its `module` byte).
        """
    def __init__(self) -> None:
        ...
    def buffered(self) -> int:
        ...
    def dispatch(self, frame: stream_frame.Frame) -> None:
        ...
    def dropped_bytes(self) -> int:
        ...
    def feed(self, data: str | bytes) -> None:
        """
        Parse and route received bytes to the registered module handlers.
        """
    def has_module(self, module_id: typing.SupportsInt | typing.SupportsIndex) -> bool:
        ...
    def register_module(self, module_id: typing.SupportsInt | typing.SupportsIndex, callback: typing.Any) -> None:
        """
        Register a handler `callback(frame: stream_frame.Frame)` for a module id (pass None to unregister).
        """
    def reset(self) -> None:
        ...
    def unregister_module(self, module_id: typing.SupportsInt | typing.SupportsIndex) -> None:
        ...
class Twist2d:
    """
    A planar body velocity (or displacement), in float.
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    def __add__(self, arg0: Twist2d) -> Twist2d:
        ...
    def __copy__(self) -> Twist2d:
        ...
    def __deepcopy__(self, memo: dict) -> Twist2d:
        ...
    def __eq__(self, arg0: Twist2d) -> bool:  # type: ignore[override]
        ...
    def __init__(self, vx: typing.SupportsFloat | typing.SupportsIndex = 0.0, vy: typing.SupportsFloat | typing.SupportsIndex = 0.0, wz: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __mul__(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> Twist2d:
        ...
    def __ne__(self, arg0: Twist2d) -> bool:  # type: ignore[override]
        ...
    def __neg__(self) -> Twist2d:
        ...
    def __repr__(self) -> str:
        ...
    def __rmul__(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> Twist2d:
        ...
    def __sub__(self, arg0: Twist2d) -> Twist2d:
        ...
    def is_finite(self) -> bool:
        """
        Whether every component is finite.
        """
    def is_near(self, other: Twist2d, tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        Whether each component is within tolerance of other's.
        """
    @property
    def vx(self) -> float:
        """
        forward, m/s (or m for a displacement)
        """
    @vx.setter
    def vx(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def vy(self) -> float:
        """
        left, m/s (or m)
        """
    @vy.setter
    def vy(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def wz(self) -> float:
        """
        counter-clockwise, rad/s (or rad)
        """
    @wz.setter
    def wz(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class Twist2f64:
    """
    A planar body velocity (or displacement), in double.
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    def __add__(self, arg0: Twist2f64) -> Twist2f64:
        ...
    def __copy__(self) -> Twist2f64:
        ...
    def __deepcopy__(self, memo: dict) -> Twist2f64:
        ...
    def __eq__(self, arg0: Twist2f64) -> bool:  # type: ignore[override]
        ...
    def __init__(self, vx: typing.SupportsFloat | typing.SupportsIndex = 0.0, vy: typing.SupportsFloat | typing.SupportsIndex = 0.0, wz: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        ...
    def __mul__(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> Twist2f64:
        ...
    def __ne__(self, arg0: Twist2f64) -> bool:  # type: ignore[override]
        ...
    def __neg__(self) -> Twist2f64:
        ...
    def __repr__(self) -> str:
        ...
    def __rmul__(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> Twist2f64:
        ...
    def __sub__(self, arg0: Twist2f64) -> Twist2f64:
        ...
    def is_finite(self) -> bool:
        """
        Whether every component is finite.
        """
    def is_near(self, other: Twist2f64, tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        Whether each component is within tolerance of other's.
        """
    @property
    def vx(self) -> float:
        """
        forward, m/s (or m for a displacement)
        """
    @vx.setter
    def vx(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def vy(self) -> float:
        """
        left, m/s (or m)
        """
    @vy.setter
    def vy(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def wz(self) -> float:
        """
        counter-clockwise, rad/s (or rad)
        """
    @wz.setter
    def wz(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class Pose2d:
    """
    A planar pose (x, y, yaw), in double.
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    @staticmethod
    def exp(d: Twist2f64) -> Pose2d:
        """
        The pose reached from the origin by moving with a constant twist for one unit of time (the SE(2) exponential: a line or an arc).
        """
    @staticmethod
    def from_translation(translation: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], yaw: typing.SupportsFloat | typing.SupportsIndex) -> Pose2d:
        """
        A pose from a (x, y) translation and a yaw (wrapped to [-pi, pi]).
        """
    @staticmethod
    def identity() -> Pose2d:
        """
        The pose at the origin, along +x.
        """
    def __copy__(self) -> Pose2d:
        ...
    def __deepcopy__(self, memo: dict) -> Pose2d:
        ...
    def __eq__(self, arg0: Pose2d) -> bool:  # type: ignore[override]
        ...
    def __init__(self, x: typing.SupportsFloat | typing.SupportsIndex = 0.0, y: typing.SupportsFloat | typing.SupportsIndex = 0.0, yaw: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        A pose; yaw is kept as given (see wrapped()).
        """
    def __mul__(self, arg0: Pose2d) -> Pose2d:
        ...
    def __ne__(self, arg0: Pose2d) -> bool:  # type: ignore[override]
        ...
    def __repr__(self) -> str:
        ...
    def between(self, other: Pose2d) -> Pose2d:
        """
        other in this pose's frame.
        """
    def compose(self, rhs: Pose2d) -> Pose2d:
        """
        rhs, given in this pose's frame, in the frame this pose is in (also: a * b).
        """
    def inverse(self) -> Pose2d:
        """
        The pose p with compose(p) == identity().
        """
    def is_finite(self) -> bool:
        """
        Whether x, y and yaw are finite.
        """
    def is_near(self, other: Pose2d, tolerance: typing.SupportsFloat | typing.SupportsIndex, angle_tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        Whether x and y are within tolerance and the yaws within angle_tolerance (wrapped).
        """
    def log(self) -> Twist2f64:
        """
        The constant twist that reaches this pose from the origin in one unit of time.
        """
    def moved_by(self, d: Twist2f64) -> Pose2d:
        """
        This pose moved by a body displacement d along an arc: compose(exp(d)).
        """
    def rotate(self, direction: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A direction (x, y) in this pose's frame, rotated by its yaw only.
        """
    def transform(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A point (x, y) given in this pose's frame, in the frame the pose is in.
        """
    def translation(self) -> tuple[float, float]:
        """
        The position, (x, y).
        """
    def wrapped(self) -> Pose2d:
        """
        This pose with its yaw wrapped to [-pi, pi].
        """
    @property
    def x(self) -> float:
        """
        m
        """
    @x.setter
    def x(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def y(self) -> float:
        """
        m
        """
    @y.setter
    def y(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def yaw(self) -> float:
        """
        rad, counter-clockwise from +x
        """
    @yaw.setter
    def yaw(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class Pose2f:
    """
    A planar pose (x, y, yaw), in float.
    """
    __hash__: typing.ClassVar[None]  # type: ignore[assignment]
    @staticmethod
    def exp(d: Twist2d) -> Pose2f:
        """
        The pose reached from the origin by moving with a constant twist for one unit of time (the SE(2) exponential: a line or an arc).
        """
    @staticmethod
    def from_translation(translation: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], yaw: typing.SupportsFloat | typing.SupportsIndex) -> Pose2f:
        """
        A pose from a (x, y) translation and a yaw (wrapped to [-pi, pi]).
        """
    @staticmethod
    def identity() -> Pose2f:
        """
        The pose at the origin, along +x.
        """
    def __copy__(self) -> Pose2f:
        ...
    def __deepcopy__(self, memo: dict) -> Pose2f:
        ...
    def __eq__(self, arg0: Pose2f) -> bool:  # type: ignore[override]
        ...
    def __init__(self, x: typing.SupportsFloat | typing.SupportsIndex = 0.0, y: typing.SupportsFloat | typing.SupportsIndex = 0.0, yaw: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        A pose; yaw is kept as given (see wrapped()).
        """
    def __mul__(self, arg0: Pose2f) -> Pose2f:
        ...
    def __ne__(self, arg0: Pose2f) -> bool:  # type: ignore[override]
        ...
    def __repr__(self) -> str:
        ...
    def between(self, other: Pose2f) -> Pose2f:
        """
        other in this pose's frame.
        """
    def compose(self, rhs: Pose2f) -> Pose2f:
        """
        rhs, given in this pose's frame, in the frame this pose is in (also: a * b).
        """
    def inverse(self) -> Pose2f:
        """
        The pose p with compose(p) == identity().
        """
    def is_finite(self) -> bool:
        """
        Whether x, y and yaw are finite.
        """
    def is_near(self, other: Pose2f, tolerance: typing.SupportsFloat | typing.SupportsIndex, angle_tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        Whether x and y are within tolerance and the yaws within angle_tolerance (wrapped).
        """
    def log(self) -> Twist2d:
        """
        The constant twist that reaches this pose from the origin in one unit of time.
        """
    def moved_by(self, d: Twist2d) -> Pose2f:
        """
        This pose moved by a body displacement d along an arc: compose(exp(d)).
        """
    def rotate(self, direction: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A direction (x, y) in this pose's frame, rotated by its yaw only.
        """
    def transform(self, point: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float]:
        """
        A point (x, y) given in this pose's frame, in the frame the pose is in.
        """
    def translation(self) -> tuple[float, float]:
        """
        The position, (x, y).
        """
    def wrapped(self) -> Pose2f:
        """
        This pose with its yaw wrapped to [-pi, pi].
        """
    @property
    def x(self) -> float:
        """
        m
        """
    @x.setter
    def x(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def y(self) -> float:
        """
        m
        """
    @y.setter
    def y(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def yaw(self) -> float:
        """
        rad, counter-clockwise from +x
        """
    @yaw.setter
    def yaw(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class DiffDriveKinematics:
    """
    Kinematics of a differential-drive base: body velocity <-> the two motors' speeds.
    """
    class Config:
        """
        The base's geometry and how its motors are mounted.
        """
        invert_left: bool
        invert_right: bool
        def __init__(self, wheel_radius: typing.SupportsFloat | typing.SupportsIndex = 0.0, track_width: typing.SupportsFloat | typing.SupportsIndex = 0.0, gear_ratio: typing.SupportsFloat | typing.SupportsIndex = 1.0, invert_left: bool = False, invert_right: bool = False, max_motor_speed: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        @property
        def gear_ratio(self) -> float:
            """
            motor turns per wheel turn (> 0)
            """
        @gear_ratio.setter
        def gear_ratio(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def max_motor_speed(self) -> float:
            """
            rad/s at the motor shafts; 0 for no limit
            """
        @max_motor_speed.setter
        def max_motor_speed(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def track_width(self) -> float:
            """
            distance between the wheels' contact points, m (> 0)
            """
        @track_width.setter
        def track_width(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def wheel_radius(self) -> float:
            """
            m (> 0)
            """
        @wheel_radius.setter
        def wheel_radius(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class MotorSpeeds:
        """
        The two motors' speeds, rad/s at the shafts.
        """
        __hash__: typing.ClassVar[None]  # type: ignore[assignment]
        def __eq__(self, arg0: DiffDriveKinematics.MotorSpeeds) -> bool:  # type: ignore[override]
            ...
        def __init__(self, left: typing.SupportsFloat | typing.SupportsIndex = 0.0, right: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        def __ne__(self, arg0: DiffDriveKinematics.MotorSpeeds) -> bool:  # type: ignore[override]
            ...
        def __repr__(self) -> str:
            ...
        @property
        def left(self) -> float:
            ...
        @left.setter
        def left(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def right(self) -> float:
            ...
        @right.setter
        def right(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    @staticmethod
    def desaturate(motors: DiffDriveKinematics.MotorSpeeds, max_speed: typing.SupportsFloat | typing.SupportsIndex) -> DiffDriveKinematics.MotorSpeeds:
        """
        Scale two motor speeds down together so neither passes max_speed.
        """
    def __init__(self, config: DiffDriveKinematics.Config) -> None:
        ...
    def config(self) -> DiffDriveKinematics.Config:
        """
        The configuration.
        """
    def displacement(self, left_delta: typing.SupportsFloat | typing.SupportsIndex, right_delta: typing.SupportsFloat | typing.SupportsIndex) -> Twist2d:
        """
        The body displacement over a step from each motor's turn (rad at its shaft).
        """
    def is_valid(self) -> bool:
        """
        Whether radius, track width and gear ratio are > 0.
        """
    def motor_speeds(self, velocity: Twist2d) -> DiffDriveKinematics.MotorSpeeds:
        """
        The motor speeds for a body velocity (vy ignored), scaled down together to max_motor_speed.
        """
    def twist(self, motors: DiffDriveKinematics.MotorSpeeds) -> Twist2d:
        """
        The body velocity for two motor speeds.
        """
class OmniDriveKinematics3:
    """
    Kinematics of a holonomic base with 3 omni / mecanum wheels: body velocity <-> motor speeds (least squares).
    """
    class Wheel:
        """
        One wheel: where it is, how it rolls, its motor.
        """
        def __init__(self, x: typing.SupportsFloat | typing.SupportsIndex = 0.0, y: typing.SupportsFloat | typing.SupportsIndex = 0.0, roll_direction: typing.SupportsFloat | typing.SupportsIndex = 0.0, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0, gear_ratio: typing.SupportsFloat | typing.SupportsIndex = 1.0, invert: bool = False) -> None:
            ...
        @property
        def gear_ratio(self) -> float:
            """
            motor turns per wheel turn (> 0)
            """
        @gear_ratio.setter
        def gear_ratio(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def invert(self) -> bool:
            """
            the motor's positive direction drives the wheel backward
            """
        @invert.setter
        def invert(self, arg0: bool) -> None:
            ...
        @property
        def radius(self) -> float:
            """
            m (> 0)
            """
        @radius.setter
        def radius(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def roll_direction(self) -> float:
            """
            rad: the direction it drives its contact point, CCW from +x
            """
        @roll_direction.setter
        def roll_direction(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def x(self) -> float:
            """
            contact point, m forward of the body origin
            """
        @x.setter
        def x(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def y(self) -> float:
            """
            contact point, m left of the body origin
            """
        @y.setter
        def y(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class Config:
        """
        The wheels and the motors' speed limit.
        """
        def __init__(self, wheels: typing.Annotated[collections.abc.Sequence[OmniDriveKinematics3.Wheel], "FixedSize(3)"], max_motor_speed: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        @property
        def max_motor_speed(self) -> float:
            """
            rad/s at the motor shafts; 0 for no limit
            """
        @max_motor_speed.setter
        def max_motor_speed(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def wheels(self) -> typing.Annotated[list[OmniDriveKinematics3.Wheel], "FixedSize(3)"]:
            ...
        @wheels.setter
        def wheels(self, arg0: typing.Annotated[collections.abc.Sequence[OmniDriveKinematics3.Wheel], "FixedSize(3)"]) -> None:
            ...
    class Estimate:
        """
        The body velocity fit to the motor speeds, and its residual.
        """
        twist: Twist2d
        def __init__(self) -> None:
            ...
        @property
        def residual(self) -> float:
            """
            RMS of what the fit does not explain, m/s at the wheels (slip)
            """
        @residual.setter
        def residual(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    @staticmethod
    def desaturate(motors: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(3)"], max_speed: typing.SupportsFloat | typing.SupportsIndex) -> typing.Annotated[list[float], "FixedSize(3)"]:
        """
        Scale the motor speeds down together so none passes max_speed.
        """
    def __init__(self, config: OmniDriveKinematics3.Config) -> None:
        ...
    def config(self) -> OmniDriveKinematics3.Config:
        """
        The configuration.
        """
    def displacement(self, deltas: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(3)"]) -> Twist2d:
        """
        The body displacement over a step from each motor's turn (rad at its shaft).
        """
    def estimate(self, motors: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(3)"]) -> OmniDriveKinematics3.Estimate:
        """
        The body velocity that best explains the motor speeds, with its residual.
        """
    def is_full_rank(self) -> bool:
        """
        Whether the wheels determine all three of vx, vy and wz.
        """
    def is_valid(self) -> bool:
        """
        Whether every wheel is finite with radius and gear > 0.
        """
    def motor_speeds(self, velocity: Twist2d) -> typing.Annotated[list[float], "FixedSize(3)"]:
        """
        The motor speeds (rad/s at the shafts) for a body velocity (inverse kinematics).
        """
    def twist(self, motors: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(3)"]) -> Twist2d:
        """
        The body velocity for the motor speeds (forward kinematics, least squares).
        """
class OmniDriveKinematics4:
    """
    Kinematics of a holonomic base with 4 omni / mecanum wheels: body velocity <-> motor speeds (least squares).
    """
    class Wheel:
        """
        One wheel: where it is, how it rolls, its motor.
        """
        def __init__(self, x: typing.SupportsFloat | typing.SupportsIndex = 0.0, y: typing.SupportsFloat | typing.SupportsIndex = 0.0, roll_direction: typing.SupportsFloat | typing.SupportsIndex = 0.0, radius: typing.SupportsFloat | typing.SupportsIndex = 0.0, gear_ratio: typing.SupportsFloat | typing.SupportsIndex = 1.0, invert: bool = False) -> None:
            ...
        @property
        def gear_ratio(self) -> float:
            """
            motor turns per wheel turn (> 0)
            """
        @gear_ratio.setter
        def gear_ratio(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def invert(self) -> bool:
            """
            the motor's positive direction drives the wheel backward
            """
        @invert.setter
        def invert(self, arg0: bool) -> None:
            ...
        @property
        def radius(self) -> float:
            """
            m (> 0)
            """
        @radius.setter
        def radius(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def roll_direction(self) -> float:
            """
            rad: the direction it drives its contact point, CCW from +x
            """
        @roll_direction.setter
        def roll_direction(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def x(self) -> float:
            """
            contact point, m forward of the body origin
            """
        @x.setter
        def x(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def y(self) -> float:
            """
            contact point, m left of the body origin
            """
        @y.setter
        def y(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class Config:
        """
        The wheels and the motors' speed limit.
        """
        def __init__(self, wheels: typing.Annotated[collections.abc.Sequence[OmniDriveKinematics4.Wheel], "FixedSize(4)"], max_motor_speed: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        @property
        def max_motor_speed(self) -> float:
            """
            rad/s at the motor shafts; 0 for no limit
            """
        @max_motor_speed.setter
        def max_motor_speed(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def wheels(self) -> typing.Annotated[list[OmniDriveKinematics4.Wheel], "FixedSize(4)"]:
            ...
        @wheels.setter
        def wheels(self, arg0: typing.Annotated[collections.abc.Sequence[OmniDriveKinematics4.Wheel], "FixedSize(4)"]) -> None:
            ...
    class Estimate:
        """
        The body velocity fit to the motor speeds, and its residual.
        """
        twist: Twist2d
        def __init__(self) -> None:
            ...
        @property
        def residual(self) -> float:
            """
            RMS of what the fit does not explain, m/s at the wheels (slip)
            """
        @residual.setter
        def residual(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    @staticmethod
    def desaturate(motors: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(4)"], max_speed: typing.SupportsFloat | typing.SupportsIndex) -> typing.Annotated[list[float], "FixedSize(4)"]:
        """
        Scale the motor speeds down together so none passes max_speed.
        """
    def __init__(self, config: OmniDriveKinematics4.Config) -> None:
        ...
    def config(self) -> OmniDriveKinematics4.Config:
        """
        The configuration.
        """
    def displacement(self, deltas: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(4)"]) -> Twist2d:
        """
        The body displacement over a step from each motor's turn (rad at its shaft).
        """
    def estimate(self, motors: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(4)"]) -> OmniDriveKinematics4.Estimate:
        """
        The body velocity that best explains the motor speeds, with its residual.
        """
    def is_full_rank(self) -> bool:
        """
        Whether the wheels determine all three of vx, vy and wz.
        """
    def is_valid(self) -> bool:
        """
        Whether every wheel is finite with radius and gear > 0.
        """
    def motor_speeds(self, velocity: Twist2d) -> typing.Annotated[list[float], "FixedSize(4)"]:
        """
        The motor speeds (rad/s at the shafts) for a body velocity (inverse kinematics).
        """
    def twist(self, motors: typing.Annotated[collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], "FixedSize(4)"]) -> Twist2d:
        """
        The body velocity for the motor speeds (forward kinematics, least squares).
        """
class PlanarOdometry:
    """
    A planar pose integrated from body-frame motion, each step exactly as an arc.
    """
    @typing.overload
    def __init__(self) -> None:
        ...
    @typing.overload
    def __init__(self, start: Pose2d) -> None:
        ...
    def integrate(self, velocity: Twist2d, dt: typing.SupportsFloat | typing.SupportsIndex) -> Pose2d:
        """
        Move at a body velocity for dt seconds; returns the new pose.
        """
    @typing.overload
    def move_by(self, d: Twist2d) -> Pose2d:
        """
        Move by a body displacement (m, m, rad); returns the new pose.
        """
    @typing.overload
    def move_by(self, d: Twist2f64) -> Pose2d:
        """
        Move by a body displacement in double; returns the new pose.
        """
    def pose(self) -> Pose2d:
        """
        The pose now.
        """
    def reset(self, start: Pose2d = ...) -> None:
        """
        Start again from a pose (its yaw wrapped).
        """
class DiffDriveOdometry:
    """
    Odometry for a differential-drive base from its two motors' multiturn angles.
    """
    class Config:
        kinematics: DiffDriveKinematics.Config
        def __init__(self, kinematics: DiffDriveKinematics.Config, max_step_angle: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        @property
        def max_step_angle(self) -> float:
            """
            the most a motor may turn between two updates, rad (0: no limit)
            """
        @max_step_angle.setter
        def max_step_angle(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    @typing.overload
    def __init__(self, config: DiffDriveOdometry.Config) -> None:
        ...
    @typing.overload
    def __init__(self, kinematics: DiffDriveKinematics.Config) -> None:
        ...
    def kinematics(self) -> DiffDriveKinematics:
        """
        The kinematics.
        """
    def pose(self) -> Pose2d:
        """
        The pose.
        """
    def reset(self, start: Pose2d = ...) -> None:
        """
        Start again from a pose (the recorded angles are kept).
        """
    def resync(self) -> None:
        """
        Forget the recorded angles (keeping the pose): the next update only records them.
        """
    def update(self, left: typing.SupportsFloat | typing.SupportsIndex, right: typing.SupportsFloat | typing.SupportsIndex) -> Pose2d:
        """
        Advance to new motor angles (rad, multiturn); returns the pose.
        """
    def velocity(self, motors: DiffDriveKinematics.MotorSpeeds) -> Twist2d:
        """
        The body velocity for two motor speeds.
        """
class Plant(BaseComponent):
    """
    A simulated plant: a single-input single-output, continuous-time, linear time-invariant model with actuator (saturation, rate limit, deadband, delay), disturbance and sensor (noise, quantization) effects around it, stepped with exact zero-order-hold sampling.
    """
    class Model:
        """
        A continuous-time SISO state-space model: dx/dt = A x + B u, y = C x + D u. The builders use scipy.signal.tf2ss's realization, so a model built here and one built with scipy agree.
        """
        @staticmethod
        def dc_motor(inertia: typing.SupportsFloat | typing.SupportsIndex, damping: typing.SupportsFloat | typing.SupportsIndex, motor_constant: typing.SupportsFloat | typing.SupportsIndex, resistance: typing.SupportsFloat | typing.SupportsIndex, inductance: typing.SupportsFloat | typing.SupportsIndex, position: bool = False) -> Plant.Model:
            """
            A brushed DC motor: input voltage (V), output speed (rad/s), or the shaft angle (rad) with position=True. K / ((J s + b)(L s + R) + K^2).
            """
        @staticmethod
        def first_order(gain: typing.SupportsFloat | typing.SupportsIndex, time_constant: typing.SupportsFloat | typing.SupportsIndex) -> Plant.Model:
            """
            gain / (time_constant s + 1).
            """
        @staticmethod
        def mass_spring_damper(mass: typing.SupportsFloat | typing.SupportsIndex, damping: typing.SupportsFloat | typing.SupportsIndex, stiffness: typing.SupportsFloat | typing.SupportsIndex) -> Plant.Model:
            """
            Input force (N), output position (m): 1 / (m s^2 + c s + k).
            """
        @staticmethod
        def second_order(gain: typing.SupportsFloat | typing.SupportsIndex, natural_frequency: typing.SupportsFloat | typing.SupportsIndex, damping_ratio: typing.SupportsFloat | typing.SupportsIndex) -> Plant.Model:
            """
            gain wn^2 / (s^2 + 2 zeta wn s + wn^2).
            """
        @staticmethod
        def transfer_function(num: collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex], den: collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex]) -> Plant.Model:
            """
            The model of num(s) / den(s), coefficients highest power of s first. Raises ValueError when the transfer function is improper, has a zero denominator or is above Plant.MAX_ORDER.
            """
        @staticmethod
        def zeros_poles_gain(zeros: collections.abc.Sequence[complex | typing.SupportsComplex | typing.SupportsFloat | typing.SupportsIndex], poles: collections.abc.Sequence[complex | typing.SupportsComplex | typing.SupportsFloat | typing.SupportsIndex], gain: typing.SupportsFloat | typing.SupportsIndex) -> Plant.Model:
            """
            The model of gain * prod(s - zeros) / prod(s - poles); complex zeros and poles must come in conjugate pairs. Raises ValueError otherwise.
            """
        def __copy__(self) -> Plant.Model:
            ...
        def __deepcopy__(self, memo: dict) -> Plant.Model:
            ...
        def __init__(self, *, a: collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex] = [], b: collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex] = [], c: collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex] = [], d: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        def __repr__(self) -> str:
            ...
        def is_valid(self) -> bool:
            """
            Whether the matrix sizes agree, n <= Plant.MAX_ORDER and every entry is finite.
            """
        def order(self) -> int:
            """
            The number of states n (0: a pure gain, y = D u).
            """
        @property
        def a(self) -> list[float]:
            """
            A, n x n, row-major
            """
        @a.setter
        def a(self, arg0: collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def b(self) -> list[float]:
            """
            B, n x 1
            """
        @b.setter
        def b(self, arg0: collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def c(self) -> list[float]:
            """
            C, 1 x n
            """
        @c.setter
        def c(self, arg0: collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def d(self) -> float:
            """
            D, 1 x 1 (direct feedthrough)
            """
        @d.setter
        def d(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class Effects:
        """
        The non-ideal effects around the linear model (all off by default).
        """
        def __copy__(self) -> Plant.Effects:
            ...
        def __deepcopy__(self, memo: dict) -> Plant.Effects:
            ...
        def __init__(self, *, input_min: typing.SupportsFloat | typing.SupportsIndex = ..., input_max: typing.SupportsFloat | typing.SupportsIndex = ..., input_rate_limit: typing.SupportsFloat | typing.SupportsIndex = 0.0, deadband: typing.SupportsFloat | typing.SupportsIndex = 0.0, delay: typing.SupportsFloat | typing.SupportsIndex = 0.0, noise: typing.SupportsFloat | typing.SupportsIndex = 0.0, quantization: typing.SupportsFloat | typing.SupportsIndex = 0.0, seed: typing.SupportsInt | typing.SupportsIndex = 1) -> None:
            ...
        def is_valid(self) -> bool:
            """
            Whether input_min <= input_max (neither NaN) and the other values are finite and >= 0.
            """
        @property
        def deadband(self) -> float:
            """
            actuator dead zone half-width
            """
        @deadband.setter
        def deadband(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def delay(self) -> float:
            """
            input transport delay (s)
            """
        @delay.setter
        def delay(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def input_max(self) -> float:
            """
            actuator saturation, high
            """
        @input_max.setter
        def input_max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def input_min(self) -> float:
            """
            actuator saturation, low
            """
        @input_min.setter
        def input_min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def input_rate_limit(self) -> float:
            """
            max actuator slew (input units / s); 0 = none
            """
        @input_rate_limit.setter
        def input_rate_limit(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def noise(self) -> float:
            """
            measurement noise standard deviation
            """
        @noise.setter
        def noise(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def quantization(self) -> float:
            """
            measurement resolution; 0 = continuous
            """
        @quantization.setter
        def quantization(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def seed(self) -> int:
            """
            noise seed (same seed, same noise)
            """
        @seed.setter
        def seed(self, arg0: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
    class Config:
        """
        Configuration of a Plant.
        """
        def __copy__(self) -> Plant.Config:
            ...
        def __deepcopy__(self, memo: dict) -> Plant.Config:
            ...
        def __init__(self, *, model: Plant.Model = ..., effects: Plant.Effects = ..., log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def effects(self) -> Plant.Effects:
            """
            the effects around it
            """
        @effects.setter
        def effects(self, arg0: Plant.Effects) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            log verbosity
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def model(self) -> Plant.Model:
            """
            the linear model
            """
        @model.setter
        def model(self, arg0: Plant.Model) -> None:
            ...
    MAX_ORDER: typing.ClassVar[int] = 16
    def __init__(self, config: Plant.Config) -> None:
        """
        A plant at rest (zero state, zero input). An invalid model is replaced by a zero-order model with D = 0 (and logged).
        """
    def applied_input(self) -> float:
        """
        The input that reached the linear model on the last step (after the actuator effects and the delay, without the disturbance).
        """
    def get_config(self) -> Plant.Config:
        """
        The active configuration.
        """
    def measurement(self) -> float:
        """
        The measurement step() last returned.
        """
    def output(self) -> float:
        """
        The true output y = C x + D u (no sensor effects).
        """
    def reset(self) -> None:
        """
        Back to rest: zero state, time 0, no delayed or rate-limited input, the noise reseeded.
        """
    def set_config(self, config: Plant.Config, reset_state: bool = True) -> bool:
        """
        Change the model and effects; False (and no change) when either is invalid.
        """
    def set_state(self, values: collections.abc.Sequence[typing.SupportsFloat | typing.SupportsIndex]) -> None:
        """
        Set the state; extra values are ignored, missing ones are 0.
        """
    def state(self) -> list[float]:
        """
        The state at the end of the last step.
        """
    def step(self, input: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex, disturbance: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> float:
        """
        Hold the input for dt seconds and advance; returns the measurement at the end of the step (with noise and quantization).
        """
    def time(self) -> float:
        """
        Simulated time since the last reset(), s.
        """
class HanTrackingDifferentiator(BaseComponent):
    """
    Han tracking differentiator: smooths a reference and estimates its rate.
    """
    class Config:
        """
        Configuration of the tracking differentiator.
        """
        def __copy__(self) -> HanTrackingDifferentiator.Config:
            ...
        def __deepcopy__(self, memo: dict) -> HanTrackingDifferentiator.Config:
            ...
        def __init__(self, *, tracking_bandwidth: typing.SupportsFloat | typing.SupportsIndex, filter_factor: typing.SupportsFloat | typing.SupportsIndex = 5.0, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def filter_factor(self) -> float:
            """
            multiplier of dt for h0
            """
        @filter_factor.setter
        def filter_factor(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            log verbosity
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def tracking_bandwidth(self) -> float:
            """
            tracking aggressiveness, r
            """
        @tracking_bandwidth.setter
        def tracking_bandwidth(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class State:
        """
        State of the tracking differentiator.
        """
        def __copy__(self) -> HanTrackingDifferentiator.State:
            ...
        def __deepcopy__(self, memo: dict) -> HanTrackingDifferentiator.State:
            ...
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def position(self) -> float:
            """
            smoothed reference
            """
        @position.setter
        def position(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def rate(self) -> float:
            """
            its estimated rate
            """
        @rate.setter
        def rate(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __init__(self, config: HanTrackingDifferentiator.Config) -> None:
        ...
    def clear(self, value: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        Reset to a value at rest.
        """
    def get_config(self) -> HanTrackingDifferentiator.Config:
        """
        The configuration.
        """
    def get_state(self) -> HanTrackingDifferentiator.State:
        """
        The state.
        """
    def set_config(self, config: HanTrackingDifferentiator.Config, reset_state: bool = True) -> None:
        """
        Change the configuration.
        """
    def update(self, target: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> HanTrackingDifferentiator.State:
        """
        Advance toward a target by dt seconds; returns the state.
        """
class LinearAdrcFirstOrder(BaseComponent):
    """
    First-order linear ADRC: a linear extended state observer estimates the output and the total disturbance, and a proportional law cancels the disturbance.
    """
    class Config:
        """
        Configuration of a LinearAdrcFirstOrder.
        """
        def __copy__(self) -> LinearAdrcFirstOrder.Config:
            ...
        def __deepcopy__(self, memo: dict) -> LinearAdrcFirstOrder.Config:
            ...
        def __init__(self, *, b0: typing.SupportsFloat | typing.SupportsIndex, controller_bandwidth: typing.SupportsFloat | typing.SupportsIndex, observer_bandwidth: typing.SupportsFloat | typing.SupportsIndex, output_min: typing.SupportsFloat | typing.SupportsIndex, output_max: typing.SupportsFloat | typing.SupportsIndex, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def b0(self) -> float:
            """
            estimated plant input gain
            """
        @b0.setter
        def b0(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def controller_bandwidth(self) -> float:
            """
            rad/s
            """
        @controller_bandwidth.setter
        def controller_bandwidth(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            log verbosity
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def observer_bandwidth(self) -> float:
            """
            rad/s
            """
        @observer_bandwidth.setter
        def observer_bandwidth(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_max(self) -> float:
            """
            output upper limit
            """
        @output_max.setter
        def output_max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_min(self) -> float:
            """
            output lower limit
            """
        @output_min.setter
        def output_min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class State:
        """
        Observer and controller state.
        """
        def __copy__(self) -> LinearAdrcFirstOrder.State:
            ...
        def __deepcopy__(self, memo: dict) -> LinearAdrcFirstOrder.State:
            ...
        def __init__(self) -> None:
            ...
        @property
        def measurement(self) -> float:
            """
            last measurement
            """
        @measurement.setter
        def measurement(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output(self) -> float:
            """
            last output
            """
        @output.setter
        def output(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def reference(self) -> float:
            """
            last reference
            """
        @reference.setter
        def reference(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def z1(self) -> float:
            """
            output estimate
            """
        @z1.setter
        def z1(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def z2(self) -> float:
            """
            total disturbance estimate
            """
        @z2.setter
        def z2(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __call__(self, reference: typing.SupportsFloat | typing.SupportsIndex, measurement: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        update().
        """
    def __init__(self, config: LinearAdrcFirstOrder.Config) -> None:
        ...
    def clear(self, measurement: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        Reset the observer to a measurement, with no disturbance estimate.
        """
    def get_config(self) -> LinearAdrcFirstOrder.Config:
        """
        The configuration.
        """
    def get_state(self) -> LinearAdrcFirstOrder.State:
        """
        The observer and controller state.
        """
    def set_config(self, config: LinearAdrcFirstOrder.Config, reset_state: bool = True) -> None:
        """
        Change the configuration (and clear the state unless reset_state is False).
        """
    def update(self, reference: typing.SupportsFloat | typing.SupportsIndex, measurement: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        Advance by dt seconds; returns the (clamped) output.
        """
class LinearAdrcSecondOrder(BaseComponent):
    """
    Second-order linear ADRC: a linear extended state observer estimates the output, its rate and the total disturbance, and a PD law cancels the disturbance.
    """
    class Config:
        """
        Configuration of a LinearAdrcSecondOrder.
        """
        def __copy__(self) -> LinearAdrcSecondOrder.Config:
            ...
        def __deepcopy__(self, memo: dict) -> LinearAdrcSecondOrder.Config:
            ...
        def __init__(self, *, b0: typing.SupportsFloat | typing.SupportsIndex, controller_bandwidth: typing.SupportsFloat | typing.SupportsIndex, observer_bandwidth: typing.SupportsFloat | typing.SupportsIndex, output_min: typing.SupportsFloat | typing.SupportsIndex, output_max: typing.SupportsFloat | typing.SupportsIndex, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def b0(self) -> float:
            """
            estimated plant input gain
            """
        @b0.setter
        def b0(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def controller_bandwidth(self) -> float:
            """
            rad/s
            """
        @controller_bandwidth.setter
        def controller_bandwidth(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            log verbosity
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def observer_bandwidth(self) -> float:
            """
            rad/s
            """
        @observer_bandwidth.setter
        def observer_bandwidth(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_max(self) -> float:
            """
            output upper limit
            """
        @output_max.setter
        def output_max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_min(self) -> float:
            """
            output lower limit
            """
        @output_min.setter
        def output_min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class State:
        """
        Observer and controller state.
        """
        def __copy__(self) -> LinearAdrcSecondOrder.State:
            ...
        def __deepcopy__(self, memo: dict) -> LinearAdrcSecondOrder.State:
            ...
        def __init__(self) -> None:
            ...
        @property
        def measurement(self) -> float:
            """
            last measurement
            """
        @measurement.setter
        def measurement(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output(self) -> float:
            """
            last output
            """
        @output.setter
        def output(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def reference(self) -> float:
            """
            last reference
            """
        @reference.setter
        def reference(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def reference_rate(self) -> float:
            """
            last reference rate
            """
        @reference_rate.setter
        def reference_rate(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def z1(self) -> float:
            """
            output estimate
            """
        @z1.setter
        def z1(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def z2(self) -> float:
            """
            rate estimate
            """
        @z2.setter
        def z2(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def z3(self) -> float:
            """
            total disturbance estimate
            """
        @z3.setter
        def z3(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __call__(self, reference: typing.SupportsFloat | typing.SupportsIndex, measurement: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        update(reference, measurement, dt).
        """
    def __init__(self, config: LinearAdrcSecondOrder.Config) -> None:
        ...
    def clear(self, measurement: typing.SupportsFloat | typing.SupportsIndex = 0.0, measurement_rate: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        Reset the observer to a measurement and its rate, with no disturbance estimate.
        """
    def get_config(self) -> LinearAdrcSecondOrder.Config:
        """
        The configuration.
        """
    def get_state(self) -> LinearAdrcSecondOrder.State:
        """
        The observer and controller state.
        """
    def set_config(self, config: LinearAdrcSecondOrder.Config, reset_state: bool = True) -> None:
        """
        Change the configuration (and clear the state unless reset_state is False).
        """
    @typing.overload
    def update(self, reference: typing.SupportsFloat | typing.SupportsIndex, reference_rate: typing.SupportsFloat | typing.SupportsIndex, measurement: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        Advance by dt seconds toward a reference moving at reference_rate.
        """
    @typing.overload
    def update(self, reference: typing.SupportsFloat | typing.SupportsIndex, measurement: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        Advance by dt seconds toward a reference (its rate taken as 0).
        """
class HanAdrcFirstOrder(BaseComponent):
    """
    First-order Han (nonlinear) ADRC: a tracking differentiator, a nonlinear (fal) observer and a nonlinear feedback law.
    """
    class Config:
        """
        Configuration of a HanAdrcFirstOrder.
        """
        def __copy__(self) -> HanAdrcFirstOrder.Config:
            ...
        def __deepcopy__(self, memo: dict) -> HanAdrcFirstOrder.Config:
            ...
        def __init__(self, *, b0: typing.SupportsFloat | typing.SupportsIndex, controller_gain: typing.SupportsFloat | typing.SupportsIndex, observer_bandwidth: typing.SupportsFloat | typing.SupportsIndex, output_min: typing.SupportsFloat | typing.SupportsIndex, output_max: typing.SupportsFloat | typing.SupportsIndex, observer_alpha: typing.SupportsFloat | typing.SupportsIndex = 0.5, controller_alpha: typing.SupportsFloat | typing.SupportsIndex = 0.800000011920929, fal_delta: typing.SupportsFloat | typing.SupportsIndex = 0.009999999776482582, use_tracking_differentiator: bool = True, tracking_config: HanTrackingDifferentiator.Config = ..., log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def b0(self) -> float:
            """
            estimated plant input gain
            """
        @b0.setter
        def b0(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def controller_alpha(self) -> float:
            """
            fal() exponent of the feedback
            """
        @controller_alpha.setter
        def controller_alpha(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def controller_gain(self) -> float:
            """
            nonlinear feedback gain
            """
        @controller_gain.setter
        def controller_gain(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def fal_delta(self) -> float:
            """
            fal()'s linear region half-width
            """
        @fal_delta.setter
        def fal_delta(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            log verbosity
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def observer_alpha(self) -> float:
            """
            fal() exponent of the observer's disturbance state
            """
        @observer_alpha.setter
        def observer_alpha(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def observer_bandwidth(self) -> float:
            """
            rad/s
            """
        @observer_bandwidth.setter
        def observer_bandwidth(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_max(self) -> float:
            """
            output upper limit
            """
        @output_max.setter
        def output_max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_min(self) -> float:
            """
            output lower limit
            """
        @output_min.setter
        def output_min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def tracking_config(self) -> HanTrackingDifferentiator.Config:
            """
            the tracking differentiator's configuration
            """
        @tracking_config.setter
        def tracking_config(self, arg0: HanTrackingDifferentiator.Config) -> None:
            ...
        @property
        def use_tracking_differentiator(self) -> bool:
            """
            smooth the reference through the tracking differentiator
            """
        @use_tracking_differentiator.setter
        def use_tracking_differentiator(self, arg0: bool) -> None:
            ...
    class State:
        """
        Observer and controller state.
        """
        def __copy__(self) -> HanAdrcFirstOrder.State:
            ...
        def __deepcopy__(self, memo: dict) -> HanAdrcFirstOrder.State:
            ...
        def __init__(self) -> None:
            ...
        @property
        def measurement(self) -> float:
            """
            last measurement
            """
        @measurement.setter
        def measurement(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output(self) -> float:
            """
            last output
            """
        @output.setter
        def output(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def reference(self) -> float:
            """
            last reference
            """
        @reference.setter
        def reference(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def td_reference(self) -> float:
            """
            smoothed reference
            """
        @td_reference.setter
        def td_reference(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def z1(self) -> float:
            """
            output estimate
            """
        @z1.setter
        def z1(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def z2(self) -> float:
            """
            total disturbance estimate
            """
        @z2.setter
        def z2(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __call__(self, reference: typing.SupportsFloat | typing.SupportsIndex, measurement: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        update().
        """
    def __init__(self, config: HanAdrcFirstOrder.Config) -> None:
        ...
    def clear(self, measurement: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        Reset the observer to a measurement, with no disturbance estimate.
        """
    def get_config(self) -> HanAdrcFirstOrder.Config:
        """
        The configuration.
        """
    def get_state(self) -> HanAdrcFirstOrder.State:
        """
        The observer and controller state.
        """
    def get_tracking_state(self) -> HanTrackingDifferentiator.State:
        """
        The tracking differentiator's state.
        """
    def set_config(self, config: HanAdrcFirstOrder.Config, reset_state: bool = True) -> None:
        """
        Change the configuration (and clear the state unless reset_state is False).
        """
    def update(self, reference: typing.SupportsFloat | typing.SupportsIndex, measurement: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        Advance by dt seconds; returns the (clamped) output.
        """
class HanAdrcSecondOrder(BaseComponent):
    """
    Second-order Han (nonlinear) ADRC: a tracking differentiator, a nonlinear (fal) observer and a nonlinear PD feedback law.
    """
    class Config:
        """
        Configuration of a HanAdrcSecondOrder.
        """
        def __copy__(self) -> HanAdrcSecondOrder.Config:
            ...
        def __deepcopy__(self, memo: dict) -> HanAdrcSecondOrder.Config:
            ...
        def __init__(self, *, b0: typing.SupportsFloat | typing.SupportsIndex, position_gain: typing.SupportsFloat | typing.SupportsIndex, rate_gain: typing.SupportsFloat | typing.SupportsIndex, observer_bandwidth: typing.SupportsFloat | typing.SupportsIndex, output_min: typing.SupportsFloat | typing.SupportsIndex, output_max: typing.SupportsFloat | typing.SupportsIndex, observer_alpha1: typing.SupportsFloat | typing.SupportsIndex = 0.5, observer_alpha2: typing.SupportsFloat | typing.SupportsIndex = 0.25, controller_alpha1: typing.SupportsFloat | typing.SupportsIndex = 0.800000011920929, controller_alpha2: typing.SupportsFloat | typing.SupportsIndex = 1.5, fal_delta: typing.SupportsFloat | typing.SupportsIndex = 0.009999999776482582, use_tracking_differentiator: bool = True, tracking_config: HanTrackingDifferentiator.Config = ..., log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def b0(self) -> float:
            """
            estimated plant input gain
            """
        @b0.setter
        def b0(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def controller_alpha1(self) -> float:
            """
            fal() exponent of the position error
            """
        @controller_alpha1.setter
        def controller_alpha1(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def controller_alpha2(self) -> float:
            """
            fal() exponent of the rate error
            """
        @controller_alpha2.setter
        def controller_alpha2(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def fal_delta(self) -> float:
            """
            fal()'s linear region half-width
            """
        @fal_delta.setter
        def fal_delta(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            log verbosity
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def observer_alpha1(self) -> float:
            """
            fal() exponent of the observer's rate state
            """
        @observer_alpha1.setter
        def observer_alpha1(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def observer_alpha2(self) -> float:
            """
            fal() exponent of the observer's disturbance state
            """
        @observer_alpha2.setter
        def observer_alpha2(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def observer_bandwidth(self) -> float:
            """
            rad/s
            """
        @observer_bandwidth.setter
        def observer_bandwidth(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_max(self) -> float:
            """
            output upper limit
            """
        @output_max.setter
        def output_max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_min(self) -> float:
            """
            output lower limit
            """
        @output_min.setter
        def output_min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def position_gain(self) -> float:
            """
            position error gain
            """
        @position_gain.setter
        def position_gain(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def rate_gain(self) -> float:
            """
            rate error gain
            """
        @rate_gain.setter
        def rate_gain(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def tracking_config(self) -> HanTrackingDifferentiator.Config:
            """
            the tracking differentiator's configuration
            """
        @tracking_config.setter
        def tracking_config(self, arg0: HanTrackingDifferentiator.Config) -> None:
            ...
        @property
        def use_tracking_differentiator(self) -> bool:
            """
            smooth the reference through the tracking differentiator
            """
        @use_tracking_differentiator.setter
        def use_tracking_differentiator(self, arg0: bool) -> None:
            ...
    class State:
        """
        Observer and controller state.
        """
        def __copy__(self) -> HanAdrcSecondOrder.State:
            ...
        def __deepcopy__(self, memo: dict) -> HanAdrcSecondOrder.State:
            ...
        def __init__(self) -> None:
            ...
        @property
        def measurement(self) -> float:
            """
            last measurement
            """
        @measurement.setter
        def measurement(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output(self) -> float:
            """
            last output
            """
        @output.setter
        def output(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def reference(self) -> float:
            """
            last reference
            """
        @reference.setter
        def reference(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def td_reference(self) -> float:
            """
            smoothed reference
            """
        @td_reference.setter
        def td_reference(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def td_reference_rate(self) -> float:
            """
            its rate
            """
        @td_reference_rate.setter
        def td_reference_rate(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def z1(self) -> float:
            """
            output estimate
            """
        @z1.setter
        def z1(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def z2(self) -> float:
            """
            rate estimate
            """
        @z2.setter
        def z2(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def z3(self) -> float:
            """
            total disturbance estimate
            """
        @z3.setter
        def z3(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __call__(self, reference: typing.SupportsFloat | typing.SupportsIndex, measurement: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        update(reference, measurement, dt).
        """
    def __init__(self, config: HanAdrcSecondOrder.Config) -> None:
        ...
    def clear(self, measurement: typing.SupportsFloat | typing.SupportsIndex = 0.0, measurement_rate: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
        """
        Reset the observer to a measurement and its rate, with no disturbance estimate.
        """
    def get_config(self) -> HanAdrcSecondOrder.Config:
        """
        The configuration.
        """
    def get_state(self) -> HanAdrcSecondOrder.State:
        """
        The observer and controller state.
        """
    def get_tracking_state(self) -> HanTrackingDifferentiator.State:
        """
        The tracking differentiator's state.
        """
    def set_config(self, config: HanAdrcSecondOrder.Config, reset_state: bool = True) -> None:
        """
        Change the configuration (and clear the state unless reset_state is False).
        """
    @typing.overload
    def update(self, reference: typing.SupportsFloat | typing.SupportsIndex, reference_rate: typing.SupportsFloat | typing.SupportsIndex, measurement: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        Advance by dt seconds toward a reference moving at reference_rate.
        """
    @typing.overload
    def update(self, reference: typing.SupportsFloat | typing.SupportsIndex, measurement: typing.SupportsFloat | typing.SupportsIndex, dt: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        Advance by dt seconds toward a reference (its rate taken as 0).
        """
class ControlLoop(BaseComponent):
    """
    One SISO control loop: a reference generator, a controller (PID, first- or second-order linear ADRC, or open loop) and the plant it controls, a simulated Plant or real hardware through measure / actuate callbacks. Call step() once per period; the loop has its own clock, so a simulated run is deterministic.
    """
    class ControllerType:
        """
        The controller closing the loop.
        
        Members:
        
          open_loop : no feedback: the output is the reference
        
          pid : espp.Pid
        
          adrc_first_order : espp.LinearAdrcFirstOrder
        
          adrc_second_order : espp.LinearAdrcSecondOrder
        """
        __members__: typing.ClassVar[dict[str, ControlLoop.ControllerType]]
        adrc_first_order: typing.ClassVar[ControlLoop.ControllerType]
        adrc_second_order: typing.ClassVar[ControlLoop.ControllerType]
        open_loop: typing.ClassVar[ControlLoop.ControllerType]
        pid: typing.ClassVar[ControlLoop.ControllerType]
        @typing.overload
        def __eq__(self, other: ControlLoop.ControllerType) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        def __getstate__(self) -> int:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __ne__(self, other: ControlLoop.ControllerType) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class Waveform:
        """
        The reference waveform.
        
        Members:
        
          constant : offset
        
          step : offset, then offset + amplitude after delay
        
          square : after delay: offset + amplitude for half a period, then offset
        
          sine : after delay: offset + amplitude sin(2 pi t / period)
        
          triangle : after delay: offset up to offset + amplitude and back, each period
        """
        __members__: typing.ClassVar[dict[str, ControlLoop.Waveform]]
        constant: typing.ClassVar[ControlLoop.Waveform]
        sine: typing.ClassVar[ControlLoop.Waveform]
        square: typing.ClassVar[ControlLoop.Waveform]
        step: typing.ClassVar[ControlLoop.Waveform]
        triangle: typing.ClassVar[ControlLoop.Waveform]
        @typing.overload
        def __eq__(self, other: ControlLoop.Waveform) -> bool:
            ...
        @typing.overload
        def __eq__(self, other: typing.Any) -> bool:
            ...
        def __getstate__(self) -> int:
            ...
        def __hash__(self) -> int:
            ...
        def __index__(self) -> int:
            ...
        def __init__(self, value: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __int__(self) -> int:
            ...
        @typing.overload
        def __ne__(self, other: ControlLoop.Waveform) -> bool:
            ...
        @typing.overload
        def __ne__(self, other: typing.Any) -> bool:
            ...
        def __repr__(self) -> str:
            ...
        def __setstate__(self, state: typing.SupportsInt | typing.SupportsIndex) -> None:
            ...
        def __str__(self) -> str:
            ...
        @property
        def name(self) -> str:
            ...
        @property
        def value(self) -> int:
            ...
    class PidParams:
        """
        PID gains and limits (espp.Pid.Config).
        """
        __hash__: typing.ClassVar[None]  # type: ignore[assignment]
        def __copy__(self) -> ControlLoop.PidParams:
            ...
        def __deepcopy__(self, memo: dict) -> ControlLoop.PidParams:
            ...
        def __eq__(self, arg0: ControlLoop.PidParams) -> bool:  # type: ignore[override]
            ...
        def __init__(self, *, kp: typing.SupportsFloat | typing.SupportsIndex = 1.0, ki: typing.SupportsFloat | typing.SupportsIndex = 0.0, kd: typing.SupportsFloat | typing.SupportsIndex = 0.0, integrator_min: typing.SupportsFloat | typing.SupportsIndex = -1.0, integrator_max: typing.SupportsFloat | typing.SupportsIndex = 1.0, output_min: typing.SupportsFloat | typing.SupportsIndex = -1.0, output_max: typing.SupportsFloat | typing.SupportsIndex = 1.0) -> None:
            ...
        def __ne__(self, arg0: ControlLoop.PidParams) -> bool:  # type: ignore[override]
            ...
        def is_valid(self) -> bool:
            """
            All finite, integrator_min <= integrator_max and output_min < output_max.
            """
        @property
        def integrator_max(self) -> float:
            """
            integrator upper bound
            """
        @integrator_max.setter
        def integrator_max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def integrator_min(self) -> float:
            """
            integrator lower bound
            """
        @integrator_min.setter
        def integrator_min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def kd(self) -> float:
            """
            derivative gain (seconds)
            """
        @kd.setter
        def kd(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def ki(self) -> float:
            """
            integral gain (per second)
            """
        @ki.setter
        def ki(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def kp(self) -> float:
            """
            proportional gain
            """
        @kp.setter
        def kp(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_max(self) -> float:
            """
            output upper limit
            """
        @output_max.setter
        def output_max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_min(self) -> float:
            """
            output lower limit
            """
        @output_min.setter
        def output_min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class AdrcParams:
        """
        Linear ADRC parameters (espp.LinearAdrcFirstOrder / SecondOrder.Config).
        """
        __hash__: typing.ClassVar[None]  # type: ignore[assignment]
        def __copy__(self) -> ControlLoop.AdrcParams:
            ...
        def __deepcopy__(self, memo: dict) -> ControlLoop.AdrcParams:
            ...
        def __eq__(self, arg0: ControlLoop.AdrcParams) -> bool:  # type: ignore[override]
            ...
        def __init__(self, *, b0: typing.SupportsFloat | typing.SupportsIndex = 1.0, controller_bandwidth: typing.SupportsFloat | typing.SupportsIndex = 10.0, observer_bandwidth: typing.SupportsFloat | typing.SupportsIndex = 40.0, output_min: typing.SupportsFloat | typing.SupportsIndex = -1.0, output_max: typing.SupportsFloat | typing.SupportsIndex = 1.0) -> None:
            ...
        def __ne__(self, arg0: ControlLoop.AdrcParams) -> bool:  # type: ignore[override]
            ...
        def is_valid(self) -> bool:
            """
            All finite, b0 != 0, both bandwidths > 0 and output_min < output_max.
            """
        @property
        def b0(self) -> float:
            """
            estimated plant input gain (not 0)
            """
        @b0.setter
        def b0(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def controller_bandwidth(self) -> float:
            """
            closed-loop bandwidth, rad/s (> 0)
            """
        @controller_bandwidth.setter
        def controller_bandwidth(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def observer_bandwidth(self) -> float:
            """
            observer bandwidth, rad/s (> 0)
            """
        @observer_bandwidth.setter
        def observer_bandwidth(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_max(self) -> float:
            """
            output upper limit
            """
        @output_max.setter
        def output_max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def output_min(self) -> float:
            """
            output lower limit
            """
        @output_min.setter
        def output_min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class ControllerConfig:
        """
        The controller in use and the parameters of every type (switching keeps each one's tuning).
        """
        __hash__: typing.ClassVar[None]  # type: ignore[assignment]
        def __copy__(self) -> ControlLoop.ControllerConfig:
            ...
        def __deepcopy__(self, memo: dict) -> ControlLoop.ControllerConfig:
            ...
        def __eq__(self, arg0: ControlLoop.ControllerConfig) -> bool:  # type: ignore[override]
            ...
        def __init__(self, *, type: ControlLoop.ControllerType = ControlLoop.ControllerType.pid, pid: ControlLoop.PidParams = ..., adrc_first_order: ControlLoop.AdrcParams = ..., adrc_second_order: ControlLoop.AdrcParams = ...) -> None:
            ...
        def __ne__(self, arg0: ControlLoop.ControllerConfig) -> bool:  # type: ignore[override]
            ...
        def is_valid(self) -> bool:
            """
            The type is known and the parameters of the type in use are valid.
            """
        @property
        def adrc_first_order(self) -> ControlLoop.AdrcParams:
            """
            used by ControllerType.adrc_first_order
            """
        @adrc_first_order.setter
        def adrc_first_order(self, arg0: ControlLoop.AdrcParams) -> None:
            ...
        @property
        def adrc_second_order(self) -> ControlLoop.AdrcParams:
            """
            used by ControllerType.adrc_second_order
            """
        @adrc_second_order.setter
        def adrc_second_order(self, arg0: ControlLoop.AdrcParams) -> None:
            ...
        @property
        def pid(self) -> ControlLoop.PidParams:
            """
            used by ControllerType.pid
            """
        @pid.setter
        def pid(self, arg0: ControlLoop.PidParams) -> None:
            ...
        @property
        def type(self) -> ControlLoop.ControllerType:
            """
            the controller in use
            """
        @type.setter
        def type(self, arg0: ControlLoop.ControllerType) -> None:
            ...
    class Reference:
        """
        The reference generator: a waveform in time since the reference was set.
        """
        __hash__: typing.ClassVar[None]  # type: ignore[assignment]
        def __copy__(self) -> ControlLoop.Reference:
            ...
        def __deepcopy__(self, memo: dict) -> ControlLoop.Reference:
            ...
        def __eq__(self, arg0: ControlLoop.Reference) -> bool:  # type: ignore[override]
            ...
        def __init__(self, *, waveform: ControlLoop.Waveform = ControlLoop.Waveform.step, offset: typing.SupportsFloat | typing.SupportsIndex = 0.0, amplitude: typing.SupportsFloat | typing.SupportsIndex = 1.0, period: typing.SupportsFloat | typing.SupportsIndex = 2.0, delay: typing.SupportsFloat | typing.SupportsIndex = 0.10000000149011612) -> None:
            ...
        def __ne__(self, arg0: ControlLoop.Reference) -> bool:  # type: ignore[override]
            ...
        def is_valid(self) -> bool:
            """
            All finite, a known waveform, period > 0 and delay >= 0.
            """
        def value_at(self, t: typing.SupportsFloat | typing.SupportsIndex) -> float:
            """
            The reference t seconds after it was set.
            """
        @property
        def amplitude(self) -> float:
            """
            the waveform's height
            """
        @amplitude.setter
        def amplitude(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def delay(self) -> float:
            """
            s from being set to the waveform's start
            """
        @delay.setter
        def delay(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def offset(self) -> float:
            """
            the value before delay, and the base
            """
        @offset.setter
        def offset(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def period(self) -> float:
            """
            s (square, sine, triangle; > 0)
            """
        @period.setter
        def period(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def waveform(self) -> ControlLoop.Waveform:
            """
            the shape
            """
        @waveform.setter
        def waveform(self, arg0: ControlLoop.Waveform) -> None:
            ...
    class Signal:
        """
        The name and unit of a plant signal, for displays.
        """
        __hash__: typing.ClassVar[None]  # type: ignore[assignment]
        def __copy__(self) -> ControlLoop.Signal:
            ...
        def __deepcopy__(self, memo: dict) -> ControlLoop.Signal:
            ...
        def __eq__(self, arg0: ControlLoop.Signal) -> bool:  # type: ignore[override]
            ...
        def __init__(self, name: str = '', unit: str = '') -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def name(self) -> str:
            """
            e.g. 'speed'
            """
        @name.setter
        def name(self, arg0: str) -> None:
            ...
        @property
        def unit(self) -> str:
            """
            e.g. 'rad/s'
            """
        @unit.setter
        def unit(self, arg0: str) -> None:
            ...
    class Sample:
        """
        Every signal of the loop at the end of one step.
        """
        def __copy__(self) -> ControlLoop.Sample:
            ...
        def __deepcopy__(self, memo: dict) -> ControlLoop.Sample:
            ...
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def disturbance(self) -> float:
            """
            simulated: the disturbance on the plant input; else 0
            """
        @property
        def error(self) -> float:
            """
            reference - the measurement the controller used
            """
        @property
        def measurement(self) -> float:
            """
            the plant's (measured) output
            """
        @property
        def output(self) -> float:
            """
            the controller output applied during the step
            """
        @property
        def plant_output(self) -> float:
            """
            simulated: the true output (no sensor effects); else the measurement
            """
        @property
        def reference(self) -> float:
            """
            the reference during the step
            """
        @property
        def terms(self) -> typing.Annotated[list[float], "FixedSize(3)"]:
            """
            the controller's internals: PID p, i, d terms; first-order ADRC z1, z2, 0; second-order ADRC z1, z2, z3; open loop 0, 0, 0
            """
        @property
        def time(self) -> float:
            """
            loop time at the end of the step, s
            """
    class Config:
        """
        Configuration of a ControlLoop.
        """
        def __copy__(self) -> ControlLoop.Config:
            ...
        def __deepcopy__(self, memo: dict) -> ControlLoop.Config:
            ...
        def __init__(self, *, period: typing.SupportsFloat | typing.SupportsIndex = 0.0010000000474974513, controller: ControlLoop.ControllerConfig = ..., reference: ControlLoop.Reference = ..., plant: Plant.Config = ..., measure: collections.abc.Callable[[], typing.SupportsFloat | typing.SupportsIndex] | None = None, actuate: collections.abc.Callable[[float], None] | None = None, input: ControlLoop.Signal = ..., output: ControlLoop.Signal = ..., start_running: bool = True, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def actuate(self) -> collections.abc.Callable[[typing.SupportsFloat | typing.SupportsIndex], None] | None:
            """
            real hardware: (output: float) -> None, apply the output (with measure)
            """
        @actuate.setter
        def actuate(self, arg0: collections.abc.Callable[[float], None] | None) -> None:
            ...
        @property
        def controller(self) -> ControlLoop.ControllerConfig:
            """
            the controller and every type's tuning
            """
        @controller.setter
        def controller(self, arg0: ControlLoop.ControllerConfig) -> None:
            ...
        @property
        def input(self) -> ControlLoop.Signal:
            """
            the plant input's name and unit
            """
        @input.setter
        def input(self, arg0: ControlLoop.Signal) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            log verbosity
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def measure(self) -> collections.abc.Callable[[], float] | None:
            """
            real hardware: () -> float, read the measurement (with actuate)
            """
        @measure.setter
        def measure(self, arg0: collections.abc.Callable[[], typing.SupportsFloat | typing.SupportsIndex] | None) -> None:
            ...
        @property
        def output(self) -> ControlLoop.Signal:
            """
            the plant output's name and unit
            """
        @output.setter
        def output(self, arg0: ControlLoop.Signal) -> None:
            ...
        @property
        def period(self) -> float:
            """
            control period, s (> 0)
            """
        @period.setter
        def period(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def plant(self) -> Plant.Config:
            """
            the simulated plant, used unless both measure and actuate are set
            """
        @plant.setter
        def plant(self, arg0: Plant.Config) -> None:
            ...
        @property
        def reference(self) -> ControlLoop.Reference:
            """
            the reference generator
            """
        @reference.setter
        def reference(self, arg0: ControlLoop.Reference) -> None:
            ...
        @property
        def start_running(self) -> bool:
            """
            run from construction (else wait for set_running(True))
            """
        @start_running.setter
        def start_running(self, arg0: bool) -> None:
            ...
    def __init__(self, config: ControlLoop.Config) -> None:
        """
        Create the loop; invalid parts of the configuration are replaced by the defaults (and logged).
        """
    def controller(self) -> ControlLoop.ControllerConfig:
        """
        The controller configuration.
        """
    def disturbance(self) -> float:
        """
        The disturbance on the plant's input.
        """
    def input_signal(self) -> ControlLoop.Signal:
        """
        The plant input's name and unit.
        """
    def last_sample(self) -> ControlLoop.Sample:
        """
        The sample the last step() returned.
        """
    def output_signal(self) -> ControlLoop.Signal:
        """
        The plant output's name and unit.
        """
    def period(self) -> float:
        """
        The control period, s.
        """
    def plant(self) -> Plant.Config | None:
        """
        The simulated plant's configuration (None for real hardware).
        """
    def reference(self) -> ControlLoop.Reference:
        """
        The reference.
        """
    def reset(self) -> None:
        """
        Back to time 0: the controllers cleared, the simulated plant at rest and the reference restarted (the configurations are kept).
        """
    def running(self) -> bool:
        """
        Whether the loop is running.
        """
    def set_controller(self, config: ControlLoop.ControllerConfig) -> bool:
        """
        Change the controller; False (and no change) when the configuration is invalid.
        """
    def set_disturbance(self, disturbance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        Set the disturbance on the simulated plant's input; False for real hardware or a non-finite value.
        """
    def set_plant(self, config: Plant.Config) -> bool:
        """
        Replace the simulated plant (it starts at rest); False for real hardware or an invalid configuration.
        """
    def set_reference(self, reference: ControlLoop.Reference) -> bool:
        """
        Change the reference (it starts now); False (and no change) when it is invalid.
        """
    def set_running(self, running: bool) -> None:
        """
        Run or stop the loop (stopping real hardware applies an output of 0 once).
        """
    def set_signals(self, input: ControlLoop.Signal, output: ControlLoop.Signal) -> None:
        """
        Rename the plant's signals.
        """
    def simulated(self) -> bool:
        """
        Whether the plant is simulated (no measure / actuate callbacks).
        """
    def step(self) -> ControlLoop.Sample:
        """
        Advance one period (a no-op while stopped); returns the loop's signals at the end of the step.
        """
    def time(self) -> float:
        """
        Loop time since the last reset, s.
        """
class DifferentialDrive(BaseComponent):
    """
    A differential-drive base: a joystick-style target through a TrajectoryPlanner, a speed loop per wheel (two ControlLoops, simulated or real), then the measured wheel speeds back to the chassis' velocity and pose. Call step() once per period; it has its own clock, so a simulated run is deterministic.
    """
    class Geometry:
        """
        The base's geometry.
        """
        __hash__: typing.ClassVar[None]  # type: ignore[assignment]
        def __copy__(self) -> DifferentialDrive.Geometry:
            ...
        def __deepcopy__(self, memo: dict) -> DifferentialDrive.Geometry:
            ...
        def __eq__(self, arg0: DifferentialDrive.Geometry) -> bool:  # type: ignore[override]
            ...
        def __init__(self, *, wheel_radius: typing.SupportsFloat | typing.SupportsIndex = 0.05000000074505806, track_width: typing.SupportsFloat | typing.SupportsIndex = 0.30000001192092896) -> None:
            ...
        def __ne__(self, arg0: DifferentialDrive.Geometry) -> bool:  # type: ignore[override]
            ...
        def __repr__(self) -> str:
            ...
        def is_valid(self) -> bool:
            """
            Both finite and > 0.
            """
        def kinematics(self) -> DiffDriveKinematics.Config:
            """
            The DiffDriveKinematics.Config of a base with this geometry, at its wheels.
            """
        @property
        def track_width(self) -> float:
            """
            distance between the wheels' contact points, m (> 0)
            """
        @track_width.setter
        def track_width(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def wheel_radius(self) -> float:
            """
            m (> 0)
            """
        @wheel_radius.setter
        def wheel_radius(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class Sample:
        """
        Every signal of the base at the end of one step.
        """
        def __copy__(self) -> DifferentialDrive.Sample:
            ...
        def __deepcopy__(self, memo: dict) -> DifferentialDrive.Sample:
            ...
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def angular(self) -> float:
            """
            from the measured wheel speeds, rad/s
            """
        @property
        def heading(self) -> float:
            """
            pose, rad, wrapped to [-pi, pi]
            """
        @property
        def left(self) -> ControlLoop.Sample:
            """
            the left wheel loop (rad/s)
            """
        @property
        def linear(self) -> float:
            """
            from the measured wheel speeds, m/s
            """
        @property
        def planned_angular(self) -> float:
            """
            the planner's output, rad/s
            """
        @property
        def planned_linear(self) -> float:
            """
            the planner's output, m/s
            """
        @property
        def right(self) -> ControlLoop.Sample:
            """
            the right wheel loop (rad/s)
            """
        @property
        def target_angular(self) -> float:
            """
            the planner's target turn rate, rad/s
            """
        @property
        def target_linear(self) -> float:
            """
            the planner's target speed, m/s (the stick times the limit)
            """
        @property
        def time(self) -> float:
            """
            s
            """
        @property
        def x(self) -> float:
            """
            pose, m
            """
        @property
        def y(self) -> float:
            """
            pose, m
            """
    class Config:
        """
        Configuration of a DifferentialDrive.
        """
        def __copy__(self) -> DifferentialDrive.Config:
            ...
        def __deepcopy__(self, memo: dict) -> DifferentialDrive.Config:
            ...
        def __init__(self, *, period: typing.SupportsFloat | typing.SupportsIndex = 0.0010000000474974513, planner: TrajectoryPlanner.Config = ..., wheel: ControlLoop.Config = ..., geometry: DifferentialDrive.Geometry = ..., left_measure: collections.abc.Callable[[], typing.SupportsFloat | typing.SupportsIndex] | None = None, left_actuate: collections.abc.Callable[[float], None] | None = None, right_measure: collections.abc.Callable[[], typing.SupportsFloat | typing.SupportsIndex] | None = None, right_actuate: collections.abc.Callable[[float], None] | None = None, log_level: Logger.Verbosity = Logger.Verbosity.warn) -> None:
            ...
        @property
        def geometry(self) -> DifferentialDrive.Geometry:
            """
            wheel radius and track width
            """
        @geometry.setter
        def geometry(self, arg0: DifferentialDrive.Geometry) -> None:
            ...
        @property
        def left_actuate(self) -> collections.abc.Callable[[typing.SupportsFloat | typing.SupportsIndex], None] | None:
            """
            real left wheel: (output: float) -> None
            """
        @left_actuate.setter
        def left_actuate(self, arg0: collections.abc.Callable[[float], None] | None) -> None:
            ...
        @property
        def left_measure(self) -> collections.abc.Callable[[], float] | None:
            """
            real left wheel: () -> speed, rad/s (with left_actuate)
            """
        @left_measure.setter
        def left_measure(self, arg0: collections.abc.Callable[[], typing.SupportsFloat | typing.SupportsIndex] | None) -> None:
            ...
        @property
        def log_level(self) -> Logger.Verbosity:
            """
            log verbosity
            """
        @log_level.setter
        def log_level(self, arg0: Logger.Verbosity) -> None:
            ...
        @property
        def period(self) -> float:
            """
            wheel loop period, s (> 0)
            """
        @period.setter
        def period(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def planner(self) -> TrajectoryPlanner.Config:
            """
            the planner (limits, profiles, planning period); it always runs in manual mode here (auto_start and output_callback are ignored)
            """
        @planner.setter
        def planner(self, arg0: TrajectoryPlanner.Config) -> None:
            ...
        @property
        def right_actuate(self) -> collections.abc.Callable[[typing.SupportsFloat | typing.SupportsIndex], None] | None:
            """
            real right wheel: (output: float) -> None
            """
        @right_actuate.setter
        def right_actuate(self, arg0: collections.abc.Callable[[float], None] | None) -> None:
            ...
        @property
        def right_measure(self) -> collections.abc.Callable[[], float] | None:
            """
            real right wheel: () -> speed, rad/s (with right_actuate)
            """
        @right_measure.setter
        def right_measure(self, arg0: collections.abc.Callable[[], typing.SupportsFloat | typing.SupportsIndex] | None) -> None:
            ...
        @property
        def wheel(self) -> ControlLoop.Config:
            """
            each wheel's loop: controller and simulated motor (rad/s); its period, reference and callbacks are set by the drive
            """
        @wheel.setter
        def wheel(self, arg0: ControlLoop.Config) -> None:
            ...
    def __init__(self, config: DifferentialDrive.Config) -> None:
        """
        The base at rest at the origin, heading along +x.
        """
    def disturbance(self) -> tuple[float, float]:
        """
        The disturbances on the (left, right) wheel motors.
        """
    def geometry(self) -> DifferentialDrive.Geometry:
        """
        The geometry.
        """
    def kinematics(self) -> DiffDriveKinematics:
        """
        The DiffDriveKinematics the drive converts between the chassis and its wheels with.
        """
    def last_sample(self) -> DifferentialDrive.Sample:
        """
        The sample the last step() returned.
        """
    def period(self) -> float:
        """
        The wheel loop period, s.
        """
    def planner(self) -> TrajectoryPlanner.Config:
        """
        The planner's configuration.
        """
    def pose(self) -> Pose2d:
        """
        The pose (odometry from the measured wheel speeds) since the last reset, as a Pose2d.
        """
    def reset(self) -> None:
        """
        Back to the origin at rest: time 0, the target and planner zeroed, the wheels at rest (the configurations are kept).
        """
    def running(self) -> bool:
        """
        Whether the base is running.
        """
    def set_disturbance(self, left: typing.SupportsFloat | typing.SupportsIndex, right: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        Disturbances on the simulated wheel motors' inputs; False for real wheels or non-finite values.
        """
    def set_geometry(self, geometry: DifferentialDrive.Geometry) -> bool:
        """
        Change the geometry; False (and no change) when invalid.
        """
    def set_planner(self, config: TrajectoryPlanner.Config) -> bool:
        """
        Change the planner's limits (the planning period must be at least one wheel period); False (and no change) when refused.
        """
    def set_running(self, running: bool) -> None:
        """
        Run or stop (stopping real wheels zeroes their outputs).
        """
    def set_target(self, linear: typing.SupportsFloat | typing.SupportsIndex, angular: typing.SupportsFloat | typing.SupportsIndex) -> bool:
        """
        Set the target, linear and angular in [-1, 1] (a joystick; clamped); False for non-finite values.
        """
    def set_wheel_controller(self, config: ControlLoop.ControllerConfig) -> bool:
        """
        Both wheels' controller; False (and no change) when invalid.
        """
    def set_wheel_plant(self, config: Plant.Config) -> bool:
        """
        Both wheels' simulated motor (they restart at rest); False for real wheels or an invalid plant.
        """
    def set_wheel_signals(self, input: ControlLoop.Signal, output: ControlLoop.Signal) -> None:
        """
        Rename the wheel loops' signals.
        """
    def simulated(self) -> bool:
        """
        Whether the wheels are simulated.
        """
    def step(self) -> DifferentialDrive.Sample:
        """
        Advance one period; returns every signal at the end of the step.
        """
    def target(self) -> tuple[float, float]:
        """
        The target, (linear, angular) in [-1, 1].
        """
    def time(self) -> float:
        """
        Time since the last reset, s.
        """
    def wheel_controller(self) -> ControlLoop.ControllerConfig:
        """
        The wheels' controller configuration.
        """
    def wheel_input_signal(self) -> ControlLoop.Signal:
        """
        The wheel motors' input (the controller output).
        """
    def wheel_output_signal(self) -> ControlLoop.Signal:
        """
        The wheel motors' output (the wheel speed).
        """
    def wheel_plant(self) -> Plant.Config | None:
        """
        The wheels' simulated motor (None for real wheels).
        """
class FiveBar:
    """
    Kinematics of a planar five-bar linkage, in double: two driven arms whose distal links meet at one shared joint, with the tool on arm A's distal link. The assembly is configuration, so forward(inverse(p)) is p.
    """
    class Config:
        """
        The linkage's geometry and the assembly it is built in.
        """
        def __copy__(self) -> FiveBar.Config:
            ...
        def __deepcopy__(self, memo: dict) -> FiveBar.Config:
            ...
        def __init__(self, *, pivot_a: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), pivot_b: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), proximal_a: typing.SupportsFloat | typing.SupportsIndex = 0.0, distal_a: typing.SupportsFloat | typing.SupportsIndex = 0.0, proximal_b: typing.SupportsFloat | typing.SupportsIndex = 0.0, distal_b: typing.SupportsFloat | typing.SupportsIndex = 0.0, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), bend_a: linkage.Bend = linkage.Bend.Ccw, bend_b: linkage.Bend = linkage.Bend.Cw, closure: linkage.Side = linkage.Side.Right, knee_a: linkage.AngleRange | None = None, knee_b: linkage.AngleRange | None = None) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def bend_a(self) -> linkage.Bend:
            """
            which way knee A bends: the line from knee A to the tool turns this way from proximal A
            """
        @bend_a.setter
        def bend_a(self, arg0: linkage.Bend) -> None:
            ...
        @property
        def bend_b(self) -> linkage.Bend:
            """
            which way knee B bends: distal B turns this way from proximal B
            """
        @bend_b.setter
        def bend_b(self, arg0: linkage.Bend) -> None:
            ...
        @property
        def closure(self) -> linkage.Side:
            """
            the side of the line knee A -> knee B the joint closes on
            """
        @closure.setter
        def closure(self, arg0: linkage.Side) -> None:
            ...
        @property
        def distal_a(self) -> float:
            """
            knee A to the joint (> 0)
            """
        @distal_a.setter
        def distal_a(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def distal_b(self) -> float:
            """
            knee B to the joint (> 0)
            """
        @distal_b.setter
        def distal_b(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def knee_a(self) -> linkage.AngleRange | None:
            """
            knee A's travel (signed angle from proximal A to distal A, 0 straight); None for no stop
            """
        @knee_a.setter
        def knee_a(self, arg0: linkage.AngleRange | None) -> None:
            ...
        @property
        def knee_b(self) -> linkage.AngleRange | None:
            """
            knee B's travel, as knee_a
            """
        @knee_b.setter
        def knee_b(self, arg0: linkage.AngleRange | None) -> None:
            ...
        @property
        def pivot_a(self) -> tuple[float, float]:
            """
            arm A's driven pivot, (u, v)
            """
        @pivot_a.setter
        def pivot_a(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def pivot_b(self) -> tuple[float, float]:
            """
            arm B's driven pivot, (u, v)
            """
        @pivot_b.setter
        def pivot_b(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def proximal_a(self) -> float:
            """
            pivot A to knee A (> 0)
            """
        @proximal_a.setter
        def proximal_a(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def proximal_b(self) -> float:
            """
            pivot B to knee B (> 0)
            """
        @proximal_b.setter
        def proximal_b(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def tool(self) -> tuple[float, float]:
            """
            the tool from the joint, rigid with distal A: x along it (away from knee A), y 90 degrees counter-clockwise of it; (0, 0) puts the tool on the joint
            """
        @tool.setter
        def tool(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
    class Pose:
        """
        Every point of the linkage in one pose.
        """
        def __copy__(self) -> FiveBar.Pose:
            ...
        def __deepcopy__(self, memo: dict) -> FiveBar.Pose:
            ...
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def joint(self) -> tuple[float, float]:
            """
            the shared joint, (u, v)
            """
        @joint.setter
        def joint(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def knee_a(self) -> tuple[float, float]:
            """
            knee A, (u, v)
            """
        @knee_a.setter
        def knee_a(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def knee_angle_a(self) -> float:
            """
            signed angle from proximal A to distal A, rad in [-pi, pi]
            """
        @knee_angle_a.setter
        def knee_angle_a(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def knee_angle_b(self) -> float:
            """
            signed angle from proximal B to distal B, rad in [-pi, pi]
            """
        @knee_angle_b.setter
        def knee_angle_b(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def knee_b(self) -> tuple[float, float]:
            """
            knee B, (u, v)
            """
        @knee_b.setter
        def knee_b(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def q(self) -> tuple[float, float]:
            """
            the joint angles (q_a, q_b), rad
            """
        @q.setter
        def q(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def tool(self) -> tuple[float, float]:
            """
            the tool, (u, v)
            """
        @tool.setter
        def tool(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
    class Solution:
        """
        One assembly for a tool position, with its labels.
        """
        def __copy__(self) -> FiveBar.Solution:
            ...
        def __deepcopy__(self, memo: dict) -> FiveBar.Solution:
            ...
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def bend_a(self) -> linkage.Bend:
            """
            which way knee A bends in it
            """
        @bend_a.setter
        def bend_a(self, arg0: linkage.Bend) -> None:
            ...
        @property
        def bend_b(self) -> linkage.Bend:
            """
            which way knee B bends in it
            """
        @bend_b.setter
        def bend_b(self, arg0: linkage.Bend) -> None:
            ...
        @property
        def closure(self) -> linkage.Side:
            """
            the side of knee A -> knee B its joint is on
            """
        @closure.setter
        def closure(self, arg0: linkage.Side) -> None:
            ...
        @property
        def configured(self) -> bool:
            """
            its assembly is the configured one (bends and closure)
            """
        @configured.setter
        def configured(self, arg0: bool) -> None:
            ...
        @property
        def pose(self) -> FiveBar.Pose:
            """
            the pose; pose.tool is where it puts the tool (the position solved for, or just inside the reach when that was past it by no more than the rounding tolerance)
            """
        @pose.setter
        def pose(self, arg0: FiveBar.Pose) -> None:
            ...
        @property
        def within_knee_ranges(self) -> bool:
            """
            its knees are inside the configured ranges
            """
        @within_knee_ranges.setter
        def within_knee_ranges(self, arg0: bool) -> None:
            ...
    class Singularity:
        """
        How close a pose is to a singularity.
        """
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        def is_singular(self, tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
            """
            Whether any of serial_a, serial_b and parallel is within tolerance of 0.
            """
        @property
        def condition(self) -> float:
            """
            the Jacobian's condition number: 1 isotropic, infinite at a singularity
            """
        @condition.setter
        def condition(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def parallel(self) -> float:
            """
            |sin| of the angle between the distal links (0: they line up, and the motors cannot resist a force across them)
            """
        @parallel.setter
        def parallel(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def serial_a(self) -> float:
            """
            |sin| of the angle between proximal A and the line from knee A to the tool (0: arm A straight or folded, at the edge of the reach)
            """
        @serial_a.setter
        def serial_a(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def serial_b(self) -> float:
            """
            |sin| of the angle between proximal B and distal B (0: arm B straight or folded)
            """
        @serial_b.setter
        def serial_b(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __init__(self, config: FiveBar.Config) -> None:
        """
        Kinematics for a linkage; with an invalid config (see is_valid()) every solver returns None.
        """
    def config(self) -> FiveBar.Config:
        """
        The configuration.
        """
    def forward(self, q: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> FiveBar.Pose | None:
        """
        The pose at the joint angles q = (q_a, q_b), rad; None when the distal links cannot meet there or the pose is not in the configured assembly. A pose outside the knee ranges is returned (see within_knee_ranges()).
        """
    def inverse(self, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> FiveBar.Pose | None:
        """
        The pose that puts the tool at (u, v) in the configured assembly with the knees inside their ranges (joint angles in [-pi, pi]), or None. forward(pose.q) gives the same pose back.
        """
    def inverse_all(self, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> list[FiveBar.Solution]:
        """
        Every assembly that puts the tool at (u, v), labelled (up to four; empty when out of reach). At the reach boundary a straight knee's two bends coincide and the pose is listed once, with the configured bend.
        """
    @typing.overload
    def inverse_jacobian(self, q: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[tuple[float, float], tuple[float, float]] | None:
        """
        K as rows ((dq_a/du, dq_a/dv), (dq_b/du, dq_b/dv)), so d(q) = K d(tool): the joint speeds for a tool velocity. None where forward(q) has no pose or an arm is straight or folded.
        """
    @typing.overload
    def inverse_jacobian(self, pose: FiveBar.Pose) -> tuple[tuple[float, float], tuple[float, float]] | None:
        """
        inverse_jacobian() at a pose, without solving forward() again.
        """
    def is_valid(self) -> bool:
        """
        Whether the configuration is usable: the lengths finite and > 0, the pivots and the tool finite, the pivots apart and close enough for the arms to meet, the knee ranges (if any) valid.
        """
    @typing.overload
    def jacobian(self, q: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[tuple[float, float], tuple[float, float]] | None:
        """
        J as rows ((du/dq_a, du/dq_b), (dv/dq_a, dv/dq_b)), so d(tool) = J d(q); None where forward(q) has no pose or the distal links line up.
        """
    @typing.overload
    def jacobian(self, pose: FiveBar.Pose) -> tuple[tuple[float, float], tuple[float, float]] | None:
        """
        jacobian() at a pose, without solving forward() again.
        """
    @typing.overload
    def joint_torques(self, q: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], force: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float] | None:
        """
        The joint torques (tau_a, tau_b), counter-clockwise positive, that make the tool push with a force (tau = J^T F). To hold a weight m g pulling -v, pass force = (0, m g). None where jacobian() has none.
        """
    @typing.overload
    def joint_torques(self, pose: FiveBar.Pose, force: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float] | None:
        """
        joint_torques() at a pose, without solving forward() again.
        """
    def matches(self, pose: FiveBar.Pose) -> bool:
        """
        Whether a pose is one this machine can be in: its points where its joint angles and the links put them, in the configured assembly.
        """
    @typing.overload
    def singularity(self, q: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> FiveBar.Singularity | None:
        """
        How close the pose at q is to a singularity; None when forward(q) has none.
        """
    @typing.overload
    def singularity(self, pose: FiveBar.Pose) -> FiveBar.Singularity:
        """
        How close a pose is to a singularity.
        """
    def within_knee_ranges(self, pose: FiveBar.Pose, margin: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> bool:
        """
        Whether a pose's knees are inside the configured ranges (True for a knee with no range); margin (rad) is how far past a stop still counts, for a measured pose.
        """
class FiveBarf:
    """
    FiveBar in float: the arithmetic a microcontroller runs, to check the firmware's rounding.
    """
    class Config:
        """
        The linkage's geometry and the assembly it is built in.
        """
        def __copy__(self) -> FiveBarf.Config:
            ...
        def __deepcopy__(self, memo: dict) -> FiveBarf.Config:
            ...
        def __init__(self, *, pivot_a: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), pivot_b: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), proximal_a: typing.SupportsFloat | typing.SupportsIndex = 0.0, distal_a: typing.SupportsFloat | typing.SupportsIndex = 0.0, proximal_b: typing.SupportsFloat | typing.SupportsIndex = 0.0, distal_b: typing.SupportsFloat | typing.SupportsIndex = 0.0, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), bend_a: linkage.Bend = linkage.Bend.Ccw, bend_b: linkage.Bend = linkage.Bend.Cw, closure: linkage.Side = linkage.Side.Right, knee_a: linkage.AngleRangef | None = None, knee_b: linkage.AngleRangef | None = None) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def bend_a(self) -> linkage.Bend:
            """
            which way knee A bends: the line from knee A to the tool turns this way from proximal A
            """
        @bend_a.setter
        def bend_a(self, arg0: linkage.Bend) -> None:
            ...
        @property
        def bend_b(self) -> linkage.Bend:
            """
            which way knee B bends: distal B turns this way from proximal B
            """
        @bend_b.setter
        def bend_b(self, arg0: linkage.Bend) -> None:
            ...
        @property
        def closure(self) -> linkage.Side:
            """
            the side of the line knee A -> knee B the joint closes on
            """
        @closure.setter
        def closure(self, arg0: linkage.Side) -> None:
            ...
        @property
        def distal_a(self) -> float:
            """
            knee A to the joint (> 0)
            """
        @distal_a.setter
        def distal_a(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def distal_b(self) -> float:
            """
            knee B to the joint (> 0)
            """
        @distal_b.setter
        def distal_b(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def knee_a(self) -> linkage.AngleRangef | None:
            """
            knee A's travel (signed angle from proximal A to distal A, 0 straight); None for no stop
            """
        @knee_a.setter
        def knee_a(self, arg0: linkage.AngleRangef | None) -> None:
            ...
        @property
        def knee_b(self) -> linkage.AngleRangef | None:
            """
            knee B's travel, as knee_a
            """
        @knee_b.setter
        def knee_b(self, arg0: linkage.AngleRangef | None) -> None:
            ...
        @property
        def pivot_a(self) -> tuple[float, float]:
            """
            arm A's driven pivot, (u, v)
            """
        @pivot_a.setter
        def pivot_a(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def pivot_b(self) -> tuple[float, float]:
            """
            arm B's driven pivot, (u, v)
            """
        @pivot_b.setter
        def pivot_b(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def proximal_a(self) -> float:
            """
            pivot A to knee A (> 0)
            """
        @proximal_a.setter
        def proximal_a(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def proximal_b(self) -> float:
            """
            pivot B to knee B (> 0)
            """
        @proximal_b.setter
        def proximal_b(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def tool(self) -> tuple[float, float]:
            """
            the tool from the joint, rigid with distal A: x along it (away from knee A), y 90 degrees counter-clockwise of it; (0, 0) puts the tool on the joint
            """
        @tool.setter
        def tool(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
    class Pose:
        """
        Every point of the linkage in one pose.
        """
        def __copy__(self) -> FiveBarf.Pose:
            ...
        def __deepcopy__(self, memo: dict) -> FiveBarf.Pose:
            ...
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def joint(self) -> tuple[float, float]:
            """
            the shared joint, (u, v)
            """
        @joint.setter
        def joint(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def knee_a(self) -> tuple[float, float]:
            """
            knee A, (u, v)
            """
        @knee_a.setter
        def knee_a(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def knee_angle_a(self) -> float:
            """
            signed angle from proximal A to distal A, rad in [-pi, pi]
            """
        @knee_angle_a.setter
        def knee_angle_a(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def knee_angle_b(self) -> float:
            """
            signed angle from proximal B to distal B, rad in [-pi, pi]
            """
        @knee_angle_b.setter
        def knee_angle_b(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def knee_b(self) -> tuple[float, float]:
            """
            knee B, (u, v)
            """
        @knee_b.setter
        def knee_b(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def q(self) -> tuple[float, float]:
            """
            the joint angles (q_a, q_b), rad
            """
        @q.setter
        def q(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def tool(self) -> tuple[float, float]:
            """
            the tool, (u, v)
            """
        @tool.setter
        def tool(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
    class Solution:
        """
        One assembly for a tool position, with its labels.
        """
        def __copy__(self) -> FiveBarf.Solution:
            ...
        def __deepcopy__(self, memo: dict) -> FiveBarf.Solution:
            ...
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def bend_a(self) -> linkage.Bend:
            """
            which way knee A bends in it
            """
        @bend_a.setter
        def bend_a(self, arg0: linkage.Bend) -> None:
            ...
        @property
        def bend_b(self) -> linkage.Bend:
            """
            which way knee B bends in it
            """
        @bend_b.setter
        def bend_b(self, arg0: linkage.Bend) -> None:
            ...
        @property
        def closure(self) -> linkage.Side:
            """
            the side of knee A -> knee B its joint is on
            """
        @closure.setter
        def closure(self, arg0: linkage.Side) -> None:
            ...
        @property
        def configured(self) -> bool:
            """
            its assembly is the configured one (bends and closure)
            """
        @configured.setter
        def configured(self, arg0: bool) -> None:
            ...
        @property
        def pose(self) -> FiveBarf.Pose:
            """
            the pose; pose.tool is where it puts the tool (the position solved for, or just inside the reach when that was past it by no more than the rounding tolerance)
            """
        @pose.setter
        def pose(self, arg0: FiveBarf.Pose) -> None:
            ...
        @property
        def within_knee_ranges(self) -> bool:
            """
            its knees are inside the configured ranges
            """
        @within_knee_ranges.setter
        def within_knee_ranges(self, arg0: bool) -> None:
            ...
    class Singularity:
        """
        How close a pose is to a singularity.
        """
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        def is_singular(self, tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
            """
            Whether any of serial_a, serial_b and parallel is within tolerance of 0.
            """
        @property
        def condition(self) -> float:
            """
            the Jacobian's condition number: 1 isotropic, infinite at a singularity
            """
        @condition.setter
        def condition(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def parallel(self) -> float:
            """
            |sin| of the angle between the distal links (0: they line up, and the motors cannot resist a force across them)
            """
        @parallel.setter
        def parallel(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def serial_a(self) -> float:
            """
            |sin| of the angle between proximal A and the line from knee A to the tool (0: arm A straight or folded, at the edge of the reach)
            """
        @serial_a.setter
        def serial_a(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def serial_b(self) -> float:
            """
            |sin| of the angle between proximal B and distal B (0: arm B straight or folded)
            """
        @serial_b.setter
        def serial_b(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __init__(self, config: FiveBarf.Config) -> None:
        """
        Kinematics for a linkage; with an invalid config (see is_valid()) every solver returns None.
        """
    def config(self) -> FiveBarf.Config:
        """
        The configuration.
        """
    def forward(self, q: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> FiveBarf.Pose | None:
        """
        The pose at the joint angles q = (q_a, q_b), rad; None when the distal links cannot meet there or the pose is not in the configured assembly. A pose outside the knee ranges is returned (see within_knee_ranges()).
        """
    def inverse(self, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> FiveBarf.Pose | None:
        """
        The pose that puts the tool at (u, v) in the configured assembly with the knees inside their ranges (joint angles in [-pi, pi]), or None. forward(pose.q) gives the same pose back.
        """
    def inverse_all(self, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> list[FiveBarf.Solution]:
        """
        Every assembly that puts the tool at (u, v), labelled (up to four; empty when out of reach). At the reach boundary a straight knee's two bends coincide and the pose is listed once, with the configured bend.
        """
    @typing.overload
    def inverse_jacobian(self, q: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[tuple[float, float], tuple[float, float]] | None:
        """
        K as rows ((dq_a/du, dq_a/dv), (dq_b/du, dq_b/dv)), so d(q) = K d(tool): the joint speeds for a tool velocity. None where forward(q) has no pose or an arm is straight or folded.
        """
    @typing.overload
    def inverse_jacobian(self, pose: FiveBarf.Pose) -> tuple[tuple[float, float], tuple[float, float]] | None:
        """
        inverse_jacobian() at a pose, without solving forward() again.
        """
    def is_valid(self) -> bool:
        """
        Whether the configuration is usable: the lengths finite and > 0, the pivots and the tool finite, the pivots apart and close enough for the arms to meet, the knee ranges (if any) valid.
        """
    @typing.overload
    def jacobian(self, q: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[tuple[float, float], tuple[float, float]] | None:
        """
        J as rows ((du/dq_a, du/dq_b), (dv/dq_a, dv/dq_b)), so d(tool) = J d(q); None where forward(q) has no pose or the distal links line up.
        """
    @typing.overload
    def jacobian(self, pose: FiveBarf.Pose) -> tuple[tuple[float, float], tuple[float, float]] | None:
        """
        jacobian() at a pose, without solving forward() again.
        """
    @typing.overload
    def joint_torques(self, q: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], force: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float] | None:
        """
        The joint torques (tau_a, tau_b), counter-clockwise positive, that make the tool push with a force (tau = J^T F). To hold a weight m g pulling -v, pass force = (0, m g). None where jacobian() has none.
        """
    @typing.overload
    def joint_torques(self, pose: FiveBarf.Pose, force: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> tuple[float, float] | None:
        """
        joint_torques() at a pose, without solving forward() again.
        """
    def matches(self, pose: FiveBarf.Pose) -> bool:
        """
        Whether a pose is one this machine can be in: its points where its joint angles and the links put them, in the configured assembly.
        """
    @typing.overload
    def singularity(self, q: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> FiveBarf.Singularity | None:
        """
        How close the pose at q is to a singularity; None when forward(q) has none.
        """
    @typing.overload
    def singularity(self, pose: FiveBarf.Pose) -> FiveBarf.Singularity:
        """
        How close a pose is to a singularity.
        """
    def within_knee_ranges(self, pose: FiveBarf.Pose, margin: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> bool:
        """
        Whether a pose's knees are inside the configured ranges (True for a knee with no range); margin (rad) is how far past a stop still counts, for a measured pose.
        """
class FourBar:
    """
    Kinematics of a planar four-bar linkage, in double: a driven crank, a coupler and a rocker, with the tool on the rocker or the coupler. inverse() finds the crank angle for the tool's height, or its position along any axis.
    """
    class Config:
        """
        The linkage's geometry and the assembly it is built in.
        """
        @staticmethod
        def from_points(*, pivot_a: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], pivot_b: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], crank_pin: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], joint: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], tool_pin: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], tool_link: linkage.Link = linkage.Link.Rocker, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] | None = None) -> FourBar.Config:
            """
            The configuration of a linkage drawn in one pose: its joints there, (u, v). tool_pin is the point of tool_link that carries the tool; tool is the tool, when a parallel link holds it off that pin. Set travel separately.
            """
        @staticmethod
        def parallelogram(*, pivot_a: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], pivot_b: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], arm: typing.SupportsFloat | typing.SupportsIndex, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), tool_link: linkage.Link = linkage.Link.Coupler) -> FourBar.Config:
            """
            A parallelogram: crank and rocker are arm long, the coupler keeps the direction of pivot A -> pivot B, and it stays one all the way round. Set travel separately.
            """
        def __copy__(self) -> FourBar.Config:
            ...
        def __deepcopy__(self, memo: dict) -> FourBar.Config:
            ...
        def __init__(self, *, pivot_a: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), pivot_b: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), crank: typing.SupportsFloat | typing.SupportsIndex = 0.0, coupler: typing.SupportsFloat | typing.SupportsIndex = 0.0, rocker: typing.SupportsFloat | typing.SupportsIndex = 0.0, closure: linkage.Side = linkage.Side.Left, tool_link: linkage.Link = linkage.Link.Rocker, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), parallel_offset: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), travel: linkage.AngleRange | None = None) -> None:
            ...
        def __repr__(self) -> str:
            ...
        def opposite_links_equal(self) -> bool:
            """
            Whether opposite links are equal, to about a millionth of the linkage's size: a parallelogram (closure Left) or its crossed form (Right).
            """
        @property
        def closure(self) -> linkage.Side:
            """
            the side of the line crank pin -> pivot B the joint is on (with opposite links equal: Left the parallelogram, Right the crossed form)
            """
        @closure.setter
        def closure(self, arg0: linkage.Side) -> None:
            ...
        @property
        def coupler(self) -> float:
            """
            the crank's pin to the joint (> 0)
            """
        @coupler.setter
        def coupler(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def crank(self) -> float:
            """
            pivot A to the crank's pin (> 0)
            """
        @crank.setter
        def crank(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def parallel_offset(self) -> tuple[float, float]:
            """
            added to the tool in the plane, whatever the pose: the tool on a part a parallel link keeps at a fixed angle
            """
        @parallel_offset.setter
        def parallel_offset(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def pivot_a(self) -> tuple[float, float]:
            """
            the crank's fixed, driven pivot, (u, v)
            """
        @pivot_a.setter
        def pivot_a(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def pivot_b(self) -> tuple[float, float]:
            """
            the rocker's fixed pivot, (u, v)
            """
        @pivot_b.setter
        def pivot_b(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def rocker(self) -> float:
            """
            pivot B to the joint (> 0)
            """
        @rocker.setter
        def rocker(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def tool(self) -> tuple[float, float]:
            """
            the tool from the joint, rigid with tool_link: x along the link (away from its other end), y 90 degrees counter-clockwise of it; (0, 0) puts it on the joint
            """
        @tool.setter
        def tool(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def tool_link(self) -> linkage.Link:
            """
            the link the tool is rigid with
            """
        @tool_link.setter
        def tool_link(self, arg0: linkage.Link) -> None:
            ...
        @property
        def travel(self) -> linkage.AngleRange | None:
            """
            the crank's travel, modulo 2 pi; None for all of it
            """
        @travel.setter
        def travel(self, arg0: linkage.AngleRange | None) -> None:
            ...
    class Pose:
        """
        Every point of the linkage in one pose.
        """
        def __copy__(self) -> FourBar.Pose:
            ...
        def __deepcopy__(self, memo: dict) -> FourBar.Pose:
            ...
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def coupler_angle(self) -> float:
            """
            direction from the crank's pin to the joint, rad in [-pi, pi]
            """
        @coupler_angle.setter
        def coupler_angle(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def crank_pin(self) -> tuple[float, float]:
            """
            where the crank meets the coupler, (u, v)
            """
        @crank_pin.setter
        def crank_pin(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def joint(self) -> tuple[float, float]:
            """
            where the coupler meets the rocker, (u, v)
            """
        @joint.setter
        def joint(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def q(self) -> float:
            """
            the crank angle, rad
            """
        @q.setter
        def q(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def rocker_angle(self) -> float:
            """
            direction from pivot B to the joint, rad in [-pi, pi]
            """
        @rocker_angle.setter
        def rocker_angle(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def tool(self) -> tuple[float, float]:
            """
            the tool, (u, v)
            """
        @tool.setter
        def tool(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
    class Singularity:
        """
        How close a pose is to a singularity.
        """
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        def is_singular(self, tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
            """
            Whether either is within tolerance of 0.
            """
        @property
        def toggle(self) -> float:
            """
            |sin| of the angle between the crank and the coupler (0: the rocker stops and turns back, and a load on it needs no torque)
            """
        @toggle.setter
        def toggle(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def transmission(self) -> float:
            """
            |sin| of the angle between the coupler and the rocker (0: a dead point, the end of the crank's travel)
            """
        @transmission.setter
        def transmission(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __init__(self, config: FourBar.Config) -> None:
        """
        Kinematics for a linkage; with an invalid config (see is_valid()) every solver returns None.
        """
    def config(self) -> FourBar.Config:
        """
        The configuration.
        """
    def forward(self, q: typing.SupportsFloat | typing.SupportsIndex) -> FourBar.Pose | None:
        """
        The pose at a crank angle, rad; None when the links cannot close there. A pose outside the travel is returned (see within_travel()).
        """
    def inverse(self, axis: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], value: typing.SupportsFloat | typing.SupportsIndex) -> FourBar.Pose | None:
        """
        The pose in the travel whose tool is at value along axis: axis (0, 1) for its height. None when there is none, or more than one (see inverse_all()).
        """
    def inverse_all(self, axis: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], value: typing.SupportsFloat | typing.SupportsIndex) -> list[FourBar.Pose]:
        """
        Every pose in the travel whose tool is at value along axis, by crank angle.
        """
    def is_valid(self) -> bool:
        """
        Whether the configuration is usable: the lengths finite and > 0, the points finite, the pivots apart, the links able to close at some crank angle, the travel (if any) valid.
        """
    @typing.overload
    def jacobian(self, q: typing.SupportsFloat | typing.SupportsIndex) -> tuple[float, float] | None:
        """
        (du/dq, dv/dq): the tool's velocity per rad/s of the crank; None where forward(q) has no pose or at a dead point.
        """
    @typing.overload
    def jacobian(self, pose: FourBar.Pose) -> tuple[float, float] | None:
        """
        jacobian() at a pose, without solving forward() again.
        """
    @typing.overload
    def joint_torque(self, q: typing.SupportsFloat | typing.SupportsIndex, force: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> float | None:
        """
        The crank torque, counter-clockwise positive, that makes the tool push with a force. To hold a weight m g pulling -v, pass force = (0, m g). None where jacobian() has none.
        """
    @typing.overload
    def joint_torque(self, pose: FourBar.Pose, force: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> float | None:
        """
        joint_torque() at a pose, without solving forward() again.
        """
    def matches(self, pose: FourBar.Pose) -> bool:
        """
        Whether a pose is one this machine can be in: its points where its joint angles and the links put them, in the configured assembly.
        """
    @typing.overload
    def singularity(self, q: typing.SupportsFloat | typing.SupportsIndex) -> FourBar.Singularity | None:
        """
        How close the pose at q is to a singularity; None when forward(q) has none.
        """
    @typing.overload
    def singularity(self, pose: FourBar.Pose) -> FourBar.Singularity:
        """
        How close a pose is to a singularity.
        """
    def within_travel(self, pose: FourBar.Pose, margin: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> bool:
        """
        Whether a pose's crank is inside the travel (True with none); margin (rad) is how far past a stop still counts, for a measured pose.
        """
class FourBarf:
    """
    FourBar in float: the arithmetic a microcontroller runs, to check the firmware's rounding.
    """
    class Config:
        """
        The linkage's geometry and the assembly it is built in.
        """
        @staticmethod
        def from_points(*, pivot_a: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], pivot_b: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], crank_pin: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], joint: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], tool_pin: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], tool_link: linkage.Link = linkage.Link.Rocker, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] | None = None) -> FourBarf.Config:
            """
            The configuration of a linkage drawn in one pose: its joints there, (u, v). tool_pin is the point of tool_link that carries the tool; tool is the tool, when a parallel link holds it off that pin. Set travel separately.
            """
        @staticmethod
        def parallelogram(*, pivot_a: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], pivot_b: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], arm: typing.SupportsFloat | typing.SupportsIndex, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), tool_link: linkage.Link = linkage.Link.Coupler) -> FourBarf.Config:
            """
            A parallelogram: crank and rocker are arm long, the coupler keeps the direction of pivot A -> pivot B, and it stays one all the way round. Set travel separately.
            """
        def __copy__(self) -> FourBarf.Config:
            ...
        def __deepcopy__(self, memo: dict) -> FourBarf.Config:
            ...
        def __init__(self, *, pivot_a: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), pivot_b: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), crank: typing.SupportsFloat | typing.SupportsIndex = 0.0, coupler: typing.SupportsFloat | typing.SupportsIndex = 0.0, rocker: typing.SupportsFloat | typing.SupportsIndex = 0.0, closure: linkage.Side = linkage.Side.Left, tool_link: linkage.Link = linkage.Link.Rocker, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), parallel_offset: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), travel: linkage.AngleRangef | None = None) -> None:
            ...
        def __repr__(self) -> str:
            ...
        def opposite_links_equal(self) -> bool:
            """
            Whether opposite links are equal, to about a millionth of the linkage's size: a parallelogram (closure Left) or its crossed form (Right).
            """
        @property
        def closure(self) -> linkage.Side:
            """
            the side of the line crank pin -> pivot B the joint is on (with opposite links equal: Left the parallelogram, Right the crossed form)
            """
        @closure.setter
        def closure(self, arg0: linkage.Side) -> None:
            ...
        @property
        def coupler(self) -> float:
            """
            the crank's pin to the joint (> 0)
            """
        @coupler.setter
        def coupler(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def crank(self) -> float:
            """
            pivot A to the crank's pin (> 0)
            """
        @crank.setter
        def crank(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def parallel_offset(self) -> tuple[float, float]:
            """
            added to the tool in the plane, whatever the pose: the tool on a part a parallel link keeps at a fixed angle
            """
        @parallel_offset.setter
        def parallel_offset(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def pivot_a(self) -> tuple[float, float]:
            """
            the crank's fixed, driven pivot, (u, v)
            """
        @pivot_a.setter
        def pivot_a(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def pivot_b(self) -> tuple[float, float]:
            """
            the rocker's fixed pivot, (u, v)
            """
        @pivot_b.setter
        def pivot_b(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def rocker(self) -> float:
            """
            pivot B to the joint (> 0)
            """
        @rocker.setter
        def rocker(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def tool(self) -> tuple[float, float]:
            """
            the tool from the joint, rigid with tool_link: x along the link (away from its other end), y 90 degrees counter-clockwise of it; (0, 0) puts it on the joint
            """
        @tool.setter
        def tool(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def tool_link(self) -> linkage.Link:
            """
            the link the tool is rigid with
            """
        @tool_link.setter
        def tool_link(self, arg0: linkage.Link) -> None:
            ...
        @property
        def travel(self) -> linkage.AngleRangef | None:
            """
            the crank's travel, modulo 2 pi; None for all of it
            """
        @travel.setter
        def travel(self, arg0: linkage.AngleRangef | None) -> None:
            ...
    class Pose:
        """
        Every point of the linkage in one pose.
        """
        def __copy__(self) -> FourBarf.Pose:
            ...
        def __deepcopy__(self, memo: dict) -> FourBarf.Pose:
            ...
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def coupler_angle(self) -> float:
            """
            direction from the crank's pin to the joint, rad in [-pi, pi]
            """
        @coupler_angle.setter
        def coupler_angle(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def crank_pin(self) -> tuple[float, float]:
            """
            where the crank meets the coupler, (u, v)
            """
        @crank_pin.setter
        def crank_pin(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def joint(self) -> tuple[float, float]:
            """
            where the coupler meets the rocker, (u, v)
            """
        @joint.setter
        def joint(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def q(self) -> float:
            """
            the crank angle, rad
            """
        @q.setter
        def q(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def rocker_angle(self) -> float:
            """
            direction from pivot B to the joint, rad in [-pi, pi]
            """
        @rocker_angle.setter
        def rocker_angle(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def tool(self) -> tuple[float, float]:
            """
            the tool, (u, v)
            """
        @tool.setter
        def tool(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
    class Singularity:
        """
        How close a pose is to a singularity.
        """
        def __init__(self) -> None:
            ...
        def __repr__(self) -> str:
            ...
        def is_singular(self, tolerance: typing.SupportsFloat | typing.SupportsIndex) -> bool:
            """
            Whether either is within tolerance of 0.
            """
        @property
        def toggle(self) -> float:
            """
            |sin| of the angle between the crank and the coupler (0: the rocker stops and turns back, and a load on it needs no torque)
            """
        @toggle.setter
        def toggle(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def transmission(self) -> float:
            """
            |sin| of the angle between the coupler and the rocker (0: a dead point, the end of the crank's travel)
            """
        @transmission.setter
        def transmission(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    def __init__(self, config: FourBarf.Config) -> None:
        """
        Kinematics for a linkage; with an invalid config (see is_valid()) every solver returns None.
        """
    def config(self) -> FourBarf.Config:
        """
        The configuration.
        """
    def forward(self, q: typing.SupportsFloat | typing.SupportsIndex) -> FourBarf.Pose | None:
        """
        The pose at a crank angle, rad; None when the links cannot close there. A pose outside the travel is returned (see within_travel()).
        """
    def inverse(self, axis: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], value: typing.SupportsFloat | typing.SupportsIndex) -> FourBarf.Pose | None:
        """
        The pose in the travel whose tool is at value along axis: axis (0, 1) for its height. None when there is none, or more than one (see inverse_all()).
        """
    def inverse_all(self, axis: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], value: typing.SupportsFloat | typing.SupportsIndex) -> list[FourBarf.Pose]:
        """
        Every pose in the travel whose tool is at value along axis, by crank angle.
        """
    def is_valid(self) -> bool:
        """
        Whether the configuration is usable: the lengths finite and > 0, the points finite, the pivots apart, the links able to close at some crank angle, the travel (if any) valid.
        """
    @typing.overload
    def jacobian(self, q: typing.SupportsFloat | typing.SupportsIndex) -> tuple[float, float] | None:
        """
        (du/dq, dv/dq): the tool's velocity per rad/s of the crank; None where forward(q) has no pose or at a dead point.
        """
    @typing.overload
    def jacobian(self, pose: FourBarf.Pose) -> tuple[float, float] | None:
        """
        jacobian() at a pose, without solving forward() again.
        """
    @typing.overload
    def joint_torque(self, q: typing.SupportsFloat | typing.SupportsIndex, force: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> float | None:
        """
        The crank torque, counter-clockwise positive, that makes the tool push with a force. To hold a weight m g pulling -v, pass force = (0, m g). None where jacobian() has none.
        """
    @typing.overload
    def joint_torque(self, pose: FourBarf.Pose, force: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> float | None:
        """
        joint_torque() at a pose, without solving forward() again.
        """
    def matches(self, pose: FourBarf.Pose) -> bool:
        """
        Whether a pose is one this machine can be in: its points where its joint angles and the links put them, in the configured assembly.
        """
    @typing.overload
    def singularity(self, q: typing.SupportsFloat | typing.SupportsIndex) -> FourBarf.Singularity | None:
        """
        How close the pose at q is to a singularity; None when forward(q) has none.
        """
    @typing.overload
    def singularity(self, pose: FourBarf.Pose) -> FourBarf.Singularity:
        """
        How close a pose is to a singularity.
        """
    def within_travel(self, pose: FourBarf.Pose, margin: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> bool:
        """
        Whether a pose's crank is inside the travel (True with none); margin (rad) is how far past a stop still counts, for a measured pose.
        """
class JointMap:
    """
    How a motor's angle maps to a linkage joint's angle and back, and the joint's travel, in double.
    """
    def __copy__(self) -> JointMap:
        ...
    def __deepcopy__(self, memo: dict) -> JointMap:
        ...
    def __init__(self, *, offset: typing.SupportsFloat | typing.SupportsIndex = 0.0, gear: typing.SupportsFloat | typing.SupportsIndex = 1.0, invert: bool = False, wrap_center: typing.SupportsFloat | typing.SupportsIndex = 0.0, min: typing.SupportsFloat | typing.SupportsIndex = -3.141592653589793, max: typing.SupportsFloat | typing.SupportsIndex = 3.141592653589793) -> None:
        ...
    def __repr__(self) -> str:
        ...
    def contains(self, link: typing.SupportsFloat | typing.SupportsIndex, margin: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> bool:
        """
        Whether a link angle (any number of turns) is inside [min, max]; margin (rad) is how far past either end still counts, for a measured angle.
        """
    def is_valid(self) -> bool:
        """
        Every value finite, gear > 0, and wrap_center - pi <= min <= wrap_center <= max <= wrap_center + pi.
        """
    def to_link(self, motor: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The link angle for a motor angle (rad, multiturn, at the motor's shaft); not wrapped.
        """
    def to_link_torque(self, motor: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The torque at the link for a motor's (N m), through a gearbox with no losses.
        """
    def to_link_velocity(self, motor: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The link's speed for a motor's, rad/s.
        """
    def to_motor(self, link: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The motor angle for a link angle (any number of turns: it is unwrapped first).
        """
    def to_motor_torque(self, link: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The motor torque that puts a torque on the link (N m), through a gearbox with no losses.
        """
    def to_motor_velocity(self, link: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The motor's speed for a link's, rad/s.
        """
    def unwrap(self, link: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        A link angle taken within pi of wrap_center.
        """
    @property
    def gear(self) -> float:
        """
        motor turns per link turn (> 0)
        """
    @gear.setter
    def gear(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def invert(self) -> bool:
        """
        the motor's positive direction turns the link clockwise
        """
    @invert.setter
    def invert(self, arg0: bool) -> None:
        ...
    @property
    def max(self) -> float:
        """
        the link's highest angle, rad (wrap_center + pi or less)
        """
    @max.setter
    def max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def min(self) -> float:
        """
        the link's lowest angle, rad (wrap_center - pi or more)
        """
    @min.setter
    def min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def offset(self) -> float:
        """
        the link angle when the motor reads 0, rad
        """
    @offset.setter
    def offset(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def wrap_center(self) -> float:
        """
        mid-travel, rad: link angles are taken within pi of it
        """
    @wrap_center.setter
    def wrap_center(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class JointMapf:
    """
    JointMap in float.
    """
    def __copy__(self) -> JointMapf:
        ...
    def __deepcopy__(self, memo: dict) -> JointMapf:
        ...
    def __init__(self, *, offset: typing.SupportsFloat | typing.SupportsIndex = 0.0, gear: typing.SupportsFloat | typing.SupportsIndex = 1.0, invert: bool = False, wrap_center: typing.SupportsFloat | typing.SupportsIndex = 0.0, min: typing.SupportsFloat | typing.SupportsIndex = -3.1415927410125732, max: typing.SupportsFloat | typing.SupportsIndex = 3.1415927410125732) -> None:
        ...
    def __repr__(self) -> str:
        ...
    def contains(self, link: typing.SupportsFloat | typing.SupportsIndex, margin: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> bool:
        """
        Whether a link angle (any number of turns) is inside [min, max]; margin (rad) is how far past either end still counts, for a measured angle.
        """
    def is_valid(self) -> bool:
        """
        Every value finite, gear > 0, and wrap_center - pi <= min <= wrap_center <= max <= wrap_center + pi.
        """
    def to_link(self, motor: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The link angle for a motor angle (rad, multiturn, at the motor's shaft); not wrapped.
        """
    def to_link_torque(self, motor: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The torque at the link for a motor's (N m), through a gearbox with no losses.
        """
    def to_link_velocity(self, motor: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The link's speed for a motor's, rad/s.
        """
    def to_motor(self, link: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The motor angle for a link angle (any number of turns: it is unwrapped first).
        """
    def to_motor_torque(self, link: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The motor torque that puts a torque on the link (N m), through a gearbox with no losses.
        """
    def to_motor_velocity(self, link: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        The motor's speed for a link's, rad/s.
        """
    def unwrap(self, link: typing.SupportsFloat | typing.SupportsIndex) -> float:
        """
        A link angle taken within pi of wrap_center.
        """
    @property
    def gear(self) -> float:
        """
        motor turns per link turn (> 0)
        """
    @gear.setter
    def gear(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def invert(self) -> bool:
        """
        the motor's positive direction turns the link clockwise
        """
    @invert.setter
    def invert(self, arg0: bool) -> None:
        ...
    @property
    def max(self) -> float:
        """
        the link's highest angle, rad (wrap_center + pi or less)
        """
    @max.setter
    def max(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def min(self) -> float:
        """
        the link's lowest angle, rad (wrap_center - pi or more)
        """
    @min.setter
    def min(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def offset(self) -> float:
        """
        the link angle when the motor reads 0, rad
        """
    @offset.setter
    def offset(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
    @property
    def wrap_center(self) -> float:
        """
        mid-travel, rad: link angles are taken within pi of it
        """
    @wrap_center.setter
    def wrap_center(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
        ...
class FiveBarWorkspace:
    """
    The poses a machine built on a FiveBar may take: every one inside all of a list of named limits. It refuses and says which limit, and never clamps.
    """
    class Limit:
        """
        One limit: a rule of espp.linkage, or a function of the pose that returns how far inside it is (>= 0 is allowed, < 0 outside), a number and not a bool. It cannot be changed: make another.
        """
        def __copy__(self) -> FiveBarWorkspace.Limit:
            ...
        def __deepcopy__(self, memo: dict) -> FiveBarWorkspace.Limit:
            ...
        def __init__(self, *, name: str, rule: linkage.JointRange | linkage.JointRegion | linkage.PointRegion | linkage.PointSide | linkage.Clearance | linkage.Conditioning | linkage.HoldingTorque | collections.abc.Callable[[FiveBar.Pose], typing.SupportsFloat | typing.SupportsIndex], keep: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def keep(self) -> float:
            """
            how far inside to stay, >= 0, in the rule's unit (the gap to leave)
            """
        @property
        def name(self) -> str:
            """
            what to call it when it refuses
            """
        @property
        def rule(self) -> linkage.JointRange | linkage.JointRegion | linkage.PointRegion | linkage.PointSide | linkage.Clearance | linkage.Conditioning | linkage.HoldingTorque | collections.abc.Callable[[FiveBar.Pose], float]:
            """
            what it checks (a copy, or the function)
            """
    class Config:
        """
        The limits, and how to apply them.
        """
        def __copy__(self) -> FiveBarWorkspace.Config:
            ...
        def __deepcopy__(self, memo: dict) -> FiveBarWorkspace.Config:
            ...
        def __init__(self, *, limits: collections.abc.Sequence[FiveBarWorkspace.Limit] = [], joint_error: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] | None = None, max_step: typing.SupportsFloat | typing.SupportsIndex = 0.0043633231) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def center(self) -> tuple[float, float] | None:
            """
            the middle of each joint's travel, rad: set it to each JointMap.wrap_center, so the way round that is checked is the one that is driven; None to take it from the limits, or else the shorter way round
            """
        @center.setter
        def center(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] | None) -> None:
            ...
        @property
        def joint_error(self) -> tuple[float, float]:
            """
            how far each joint's calibration may be out, rad: a pose has to be allowed with either or both joints off by it (what is smaller than that moves the tool can be missed)
            """
        @joint_error.setter
        def joint_error(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def limits(self) -> tuple[FiveBarWorkspace.Limit, ...]:
            """
            all of them must hold, checked in this order; to change them, assign a new list
            """
        @limits.setter
        def limits(self, arg1: collections.abc.Sequence[FiveBarWorkspace.Limit]) -> None:
            ...
        @property
        def max_step(self) -> float:
            """
            the most a joint turns between two poses checked on a move, rad, up to MAX_STEP
            """
        @max_step.setter
        def max_step(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class Check:
        """
        A pose's answer.
        """
        def __bool__(self) -> bool:
            """
            ok()
            """
        def __init__(self) -> None:
            """
            A refusal (Reason.Invalid), until a workspace answers.
            """
        def __repr__(self) -> str:
            ...
        def ok(self) -> bool:
            """
            Whether it is allowed.
            """
        @property
        def limit(self) -> int:
            """
            which of the limits, for Reason.Limit
            """
        @property
        def margin(self) -> float:
            """
            how far outside it is, < 0, in that limit's unit; 0 inside or when not known
            """
        @property
        def reason(self) -> linkage.Reason:
            """
            what refused it
            """
    class Move:
        """
        A move's answer.
        """
        def __bool__(self) -> bool:
            """
            ok()
            """
        def __init__(self) -> None:
            """
            A refusal (Reason.Invalid), until a workspace answers.
            """
        def __repr__(self) -> str:
            ...
        def ok(self) -> bool:
            """
            Whether all of it is allowed.
            """
        @property
        def check(self) -> FiveBarWorkspace.Check:
            """
            whether all of it is allowed, or what stops it; Reason.Returning for one that starts outside and ends outside, nearer
            """
        @property
        def fraction(self) -> float:
            """
            how far along it is allowed, 0 to 1
            """
        @property
        def inside(self) -> bool:
            """
            whether every pose of it is inside: False for a move that starts outside and heads back in
            """
        @property
        def pose(self) -> FiveBar.Pose:
            """
            the pose there
            """
    MAX_LIMITS: typing.ClassVar[int] = 32
    MAX_STEP: typing.ClassVar[float] = 0.09
    def __init__(self, linkage: FiveBar, config: FiveBarWorkspace.Config) -> None:
        """
        The workspace of a machine; when the limits are not usable (see is_valid()) every pose is refused.
        """
    def __repr__(self) -> str:
        ...
    def check(self, pose: FiveBar.Pose) -> FiveBarWorkspace.Check:
        """
        Whether a pose is in the workspace: ok(), or the first limit it is outside.
        """
    def check_line(self, start: FiveBar.Pose, end: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> FiveBarWorkspace.Move:
        """
        Check the way from a pose to a tool position along a straight line. One that starts outside may end outside too, nearer (Reason.Returning).
        """
    def check_move(self, start: FiveBar.Pose, end: FiveBar.Pose) -> FiveBarWorkspace.Move:
        """
        Check the way between two poses with the joints moving together. A move that starts outside a limit may go on while it never gets further out, and may end still outside (Reason.Returning).
        """
    def describe(self, check: FiveBarWorkspace.Check) -> str:
        """
        What an answer says: the limit's name, or what else refused it.
        """
    def frame(self, pose: FiveBar.Pose, body: linkage.Body) -> linkage.Frame:
        """
        Where a body of the linkage is in a pose; not finite for one it does not have.
        """
    def inverse(self, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> FiveBar.Pose | None:
        """
        The pose that puts the tool at a position; None when the linkage cannot reach it or the workspace refuses it.
        """
    def is_valid(self) -> bool:
        """
        Whether the linkage and every limit are usable; problem says what is not.
        """
    def margin(self, limit: typing.SupportsInt | typing.SupportsIndex, pose: FiveBar.Pose) -> float:
        """
        How far inside one limit a pose is (its keep taken off, the joint error at its worst), < 0 outside; nan when there is no such limit.
        """
    @property
    def config(self) -> FiveBarWorkspace.Config:
        """
        The limits (a copy).
        """
    @property
    def problem(self) -> str:
        """
        What makes it not valid: the name of the first limit that is not usable, or what else is wrong; empty when it is valid.
        """
class FiveBarWorkspacef:
    """
    The workspace in float: the arithmetic a microcontroller runs.
    """
    class Limit:
        """
        One limit: a rule of espp.linkage, or a function of the pose that returns how far inside it is (>= 0 is allowed, < 0 outside), a number and not a bool. It cannot be changed: make another.
        """
        def __copy__(self) -> FiveBarWorkspacef.Limit:
            ...
        def __deepcopy__(self, memo: dict) -> FiveBarWorkspacef.Limit:
            ...
        def __init__(self, *, name: str, rule: linkage.JointRangef | linkage.JointRegionf | linkage.PointRegionf | linkage.PointSidef | linkage.Clearancef | linkage.Conditioningf | linkage.HoldingTorquef | collections.abc.Callable[[FiveBarf.Pose], typing.SupportsFloat | typing.SupportsIndex], keep: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def keep(self) -> float:
            """
            how far inside to stay, >= 0, in the rule's unit (the gap to leave)
            """
        @property
        def name(self) -> str:
            """
            what to call it when it refuses
            """
        @property
        def rule(self) -> linkage.JointRangef | linkage.JointRegionf | linkage.PointRegionf | linkage.PointSidef | linkage.Clearancef | linkage.Conditioningf | linkage.HoldingTorquef | collections.abc.Callable[[FiveBarf.Pose], float]:
            """
            what it checks (a copy, or the function)
            """
    class Config:
        """
        The limits, and how to apply them.
        """
        def __copy__(self) -> FiveBarWorkspacef.Config:
            ...
        def __deepcopy__(self, memo: dict) -> FiveBarWorkspacef.Config:
            ...
        def __init__(self, *, limits: collections.abc.Sequence[FiveBarWorkspacef.Limit] = [], joint_error: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] = (0.0, 0.0), center: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] | None = None, max_step: typing.SupportsFloat | typing.SupportsIndex = 0.004363323096185923) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def center(self) -> tuple[float, float] | None:
            """
            the middle of each joint's travel, rad: set it to each JointMap.wrap_center, so the way round that is checked is the one that is driven; None to take it from the limits, or else the shorter way round
            """
        @center.setter
        def center(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex] | None) -> None:
            ...
        @property
        def joint_error(self) -> tuple[float, float]:
            """
            how far each joint's calibration may be out, rad: a pose has to be allowed with either or both joints off by it (what is smaller than that moves the tool can be missed)
            """
        @joint_error.setter
        def joint_error(self, arg1: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> None:
            ...
        @property
        def limits(self) -> tuple[FiveBarWorkspacef.Limit, ...]:
            """
            all of them must hold, checked in this order; to change them, assign a new list
            """
        @limits.setter
        def limits(self, arg1: collections.abc.Sequence[FiveBarWorkspacef.Limit]) -> None:
            ...
        @property
        def max_step(self) -> float:
            """
            the most a joint turns between two poses checked on a move, rad, up to MAX_STEP
            """
        @max_step.setter
        def max_step(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class Check:
        """
        A pose's answer.
        """
        def __bool__(self) -> bool:
            """
            ok()
            """
        def __init__(self) -> None:
            """
            A refusal (Reason.Invalid), until a workspace answers.
            """
        def __repr__(self) -> str:
            ...
        def ok(self) -> bool:
            """
            Whether it is allowed.
            """
        @property
        def limit(self) -> int:
            """
            which of the limits, for Reason.Limit
            """
        @property
        def margin(self) -> float:
            """
            how far outside it is, < 0, in that limit's unit; 0 inside or when not known
            """
        @property
        def reason(self) -> linkage.Reason:
            """
            what refused it
            """
    class Move:
        """
        A move's answer.
        """
        def __bool__(self) -> bool:
            """
            ok()
            """
        def __init__(self) -> None:
            """
            A refusal (Reason.Invalid), until a workspace answers.
            """
        def __repr__(self) -> str:
            ...
        def ok(self) -> bool:
            """
            Whether all of it is allowed.
            """
        @property
        def check(self) -> FiveBarWorkspacef.Check:
            """
            whether all of it is allowed, or what stops it; Reason.Returning for one that starts outside and ends outside, nearer
            """
        @property
        def fraction(self) -> float:
            """
            how far along it is allowed, 0 to 1
            """
        @property
        def inside(self) -> bool:
            """
            whether every pose of it is inside: False for a move that starts outside and heads back in
            """
        @property
        def pose(self) -> FiveBarf.Pose:
            """
            the pose there
            """
    MAX_LIMITS: typing.ClassVar[int] = 32
    MAX_STEP: typing.ClassVar[float] = 0.09000000357627869
    def __init__(self, linkage: FiveBarf, config: FiveBarWorkspacef.Config) -> None:
        """
        The workspace of a machine; when the limits are not usable (see is_valid()) every pose is refused.
        """
    def __repr__(self) -> str:
        ...
    def check(self, pose: FiveBarf.Pose) -> FiveBarWorkspacef.Check:
        """
        Whether a pose is in the workspace: ok(), or the first limit it is outside.
        """
    def check_line(self, start: FiveBarf.Pose, end: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> FiveBarWorkspacef.Move:
        """
        Check the way from a pose to a tool position along a straight line. One that starts outside may end outside too, nearer (Reason.Returning).
        """
    def check_move(self, start: FiveBarf.Pose, end: FiveBarf.Pose) -> FiveBarWorkspacef.Move:
        """
        Check the way between two poses with the joints moving together. A move that starts outside a limit may go on while it never gets further out, and may end still outside (Reason.Returning).
        """
    def describe(self, check: FiveBarWorkspacef.Check) -> str:
        """
        What an answer says: the limit's name, or what else refused it.
        """
    def frame(self, pose: FiveBarf.Pose, body: linkage.Body) -> linkage.Framef:
        """
        Where a body of the linkage is in a pose; not finite for one it does not have.
        """
    def inverse(self, tool: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]) -> FiveBarf.Pose | None:
        """
        The pose that puts the tool at a position; None when the linkage cannot reach it or the workspace refuses it.
        """
    def is_valid(self) -> bool:
        """
        Whether the linkage and every limit are usable; problem says what is not.
        """
    def margin(self, limit: typing.SupportsInt | typing.SupportsIndex, pose: FiveBarf.Pose) -> float:
        """
        How far inside one limit a pose is (its keep taken off, the joint error at its worst), < 0 outside; nan when there is no such limit.
        """
    @property
    def config(self) -> FiveBarWorkspacef.Config:
        """
        The limits (a copy).
        """
    @property
    def problem(self) -> str:
        """
        What makes it not valid: the name of the first limit that is not usable, or what else is wrong; empty when it is valid.
        """
class FourBarWorkspace:
    """
    The poses a machine built on a FourBar may take, as FiveBarWorkspace.
    """
    class Limit:
        """
        One limit: a rule of espp.linkage, or a function of the pose that returns how far inside it is (>= 0 is allowed, < 0 outside), a number and not a bool. It cannot be changed: make another.
        """
        def __copy__(self) -> FourBarWorkspace.Limit:
            ...
        def __deepcopy__(self, memo: dict) -> FourBarWorkspace.Limit:
            ...
        def __init__(self, *, name: str, rule: linkage.JointRange | linkage.JointRegion | linkage.PointRegion | linkage.PointSide | linkage.Clearance | linkage.Conditioning | linkage.HoldingTorque | collections.abc.Callable[[FourBar.Pose], typing.SupportsFloat | typing.SupportsIndex], keep: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def keep(self) -> float:
            """
            how far inside to stay, >= 0, in the rule's unit (the gap to leave)
            """
        @property
        def name(self) -> str:
            """
            what to call it when it refuses
            """
        @property
        def rule(self) -> linkage.JointRange | linkage.JointRegion | linkage.PointRegion | linkage.PointSide | linkage.Clearance | linkage.Conditioning | linkage.HoldingTorque | collections.abc.Callable[[FourBar.Pose], float]:
            """
            what it checks (a copy, or the function)
            """
    class Config:
        """
        The limits, and how to apply them.
        """
        def __copy__(self) -> FourBarWorkspace.Config:
            ...
        def __deepcopy__(self, memo: dict) -> FourBarWorkspace.Config:
            ...
        def __init__(self, *, limits: collections.abc.Sequence[FourBarWorkspace.Limit] = [], joint_error: typing.SupportsFloat | typing.SupportsIndex = 0.0, center: typing.SupportsFloat | typing.SupportsIndex | None = None, max_step: typing.SupportsFloat | typing.SupportsIndex = 0.0043633231) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def center(self) -> float | None:
            """
            the middle of each joint's travel, rad: set it to each JointMap.wrap_center, so the way round that is checked is the one that is driven; None to take it from the limits, or else the shorter way round
            """
        @center.setter
        def center(self, arg1: typing.SupportsFloat | typing.SupportsIndex | None) -> None:
            ...
        @property
        def joint_error(self) -> float:
            """
            how far each joint's calibration may be out, rad: a pose has to be allowed with either or both joints off by it (what is smaller than that moves the tool can be missed)
            """
        @joint_error.setter
        def joint_error(self, arg1: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def limits(self) -> tuple[FourBarWorkspace.Limit, ...]:
            """
            all of them must hold, checked in this order; to change them, assign a new list
            """
        @limits.setter
        def limits(self, arg1: collections.abc.Sequence[FourBarWorkspace.Limit]) -> None:
            ...
        @property
        def max_step(self) -> float:
            """
            the most a joint turns between two poses checked on a move, rad, up to MAX_STEP
            """
        @max_step.setter
        def max_step(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class Check:
        """
        A pose's answer.
        """
        def __bool__(self) -> bool:
            """
            ok()
            """
        def __init__(self) -> None:
            """
            A refusal (Reason.Invalid), until a workspace answers.
            """
        def __repr__(self) -> str:
            ...
        def ok(self) -> bool:
            """
            Whether it is allowed.
            """
        @property
        def limit(self) -> int:
            """
            which of the limits, for Reason.Limit
            """
        @property
        def margin(self) -> float:
            """
            how far outside it is, < 0, in that limit's unit; 0 inside or when not known
            """
        @property
        def reason(self) -> linkage.Reason:
            """
            what refused it
            """
    class Move:
        """
        A move's answer.
        """
        def __bool__(self) -> bool:
            """
            ok()
            """
        def __init__(self) -> None:
            """
            A refusal (Reason.Invalid), until a workspace answers.
            """
        def __repr__(self) -> str:
            ...
        def ok(self) -> bool:
            """
            Whether all of it is allowed.
            """
        @property
        def check(self) -> FourBarWorkspace.Check:
            """
            whether all of it is allowed, or what stops it; Reason.Returning for one that starts outside and ends outside, nearer
            """
        @property
        def fraction(self) -> float:
            """
            how far along it is allowed, 0 to 1
            """
        @property
        def inside(self) -> bool:
            """
            whether every pose of it is inside: False for a move that starts outside and heads back in
            """
        @property
        def pose(self) -> FourBar.Pose:
            """
            the pose there
            """
    MAX_LIMITS: typing.ClassVar[int] = 32
    MAX_STEP: typing.ClassVar[float] = 0.09
    def __init__(self, linkage: FourBar, config: FourBarWorkspace.Config) -> None:
        """
        The workspace of a machine; when the limits are not usable (see is_valid()) every pose is refused.
        """
    def __repr__(self) -> str:
        ...
    def check(self, pose: FourBar.Pose) -> FourBarWorkspace.Check:
        """
        Whether a pose is in the workspace: ok(), or the first limit it is outside.
        """
    def check_move(self, start: FourBar.Pose, end: FourBar.Pose) -> FourBarWorkspace.Move:
        """
        Check the way between two poses with the joints moving together. A move that starts outside a limit may go on while it never gets further out, and may end still outside (Reason.Returning).
        """
    def describe(self, check: FourBarWorkspace.Check) -> str:
        """
        What an answer says: the limit's name, or what else refused it.
        """
    def frame(self, pose: FourBar.Pose, body: linkage.Body) -> linkage.Frame:
        """
        Where a body of the linkage is in a pose; not finite for one it does not have.
        """
    def inverse(self, axis: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], value: typing.SupportsFloat | typing.SupportsIndex) -> FourBar.Pose | None:
        """
        The pose in the workspace whose tool has a coordinate along an axis; None when there is none, or more than one.
        """
    def is_valid(self) -> bool:
        """
        Whether the linkage and every limit are usable; problem says what is not.
        """
    def margin(self, limit: typing.SupportsInt | typing.SupportsIndex, pose: FourBar.Pose) -> float:
        """
        How far inside one limit a pose is (its keep taken off, the joint error at its worst), < 0 outside; nan when there is no such limit.
        """
    @property
    def config(self) -> FourBarWorkspace.Config:
        """
        The limits (a copy).
        """
    @property
    def problem(self) -> str:
        """
        What makes it not valid: the name of the first limit that is not usable, or what else is wrong; empty when it is valid.
        """
class FourBarWorkspacef:
    """
    The workspace in float: the arithmetic a microcontroller runs.
    """
    class Limit:
        """
        One limit: a rule of espp.linkage, or a function of the pose that returns how far inside it is (>= 0 is allowed, < 0 outside), a number and not a bool. It cannot be changed: make another.
        """
        def __copy__(self) -> FourBarWorkspacef.Limit:
            ...
        def __deepcopy__(self, memo: dict) -> FourBarWorkspacef.Limit:
            ...
        def __init__(self, *, name: str, rule: linkage.JointRangef | linkage.JointRegionf | linkage.PointRegionf | linkage.PointSidef | linkage.Clearancef | linkage.Conditioningf | linkage.HoldingTorquef | collections.abc.Callable[[FourBarf.Pose], typing.SupportsFloat | typing.SupportsIndex], keep: typing.SupportsFloat | typing.SupportsIndex = 0.0) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def keep(self) -> float:
            """
            how far inside to stay, >= 0, in the rule's unit (the gap to leave)
            """
        @property
        def name(self) -> str:
            """
            what to call it when it refuses
            """
        @property
        def rule(self) -> linkage.JointRangef | linkage.JointRegionf | linkage.PointRegionf | linkage.PointSidef | linkage.Clearancef | linkage.Conditioningf | linkage.HoldingTorquef | collections.abc.Callable[[FourBarf.Pose], float]:
            """
            what it checks (a copy, or the function)
            """
    class Config:
        """
        The limits, and how to apply them.
        """
        def __copy__(self) -> FourBarWorkspacef.Config:
            ...
        def __deepcopy__(self, memo: dict) -> FourBarWorkspacef.Config:
            ...
        def __init__(self, *, limits: collections.abc.Sequence[FourBarWorkspacef.Limit] = [], joint_error: typing.SupportsFloat | typing.SupportsIndex = 0.0, center: typing.SupportsFloat | typing.SupportsIndex | None = None, max_step: typing.SupportsFloat | typing.SupportsIndex = 0.004363323096185923) -> None:
            ...
        def __repr__(self) -> str:
            ...
        @property
        def center(self) -> float | None:
            """
            the middle of each joint's travel, rad: set it to each JointMap.wrap_center, so the way round that is checked is the one that is driven; None to take it from the limits, or else the shorter way round
            """
        @center.setter
        def center(self, arg1: typing.SupportsFloat | typing.SupportsIndex | None) -> None:
            ...
        @property
        def joint_error(self) -> float:
            """
            how far each joint's calibration may be out, rad: a pose has to be allowed with either or both joints off by it (what is smaller than that moves the tool can be missed)
            """
        @joint_error.setter
        def joint_error(self, arg1: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
        @property
        def limits(self) -> tuple[FourBarWorkspacef.Limit, ...]:
            """
            all of them must hold, checked in this order; to change them, assign a new list
            """
        @limits.setter
        def limits(self, arg1: collections.abc.Sequence[FourBarWorkspacef.Limit]) -> None:
            ...
        @property
        def max_step(self) -> float:
            """
            the most a joint turns between two poses checked on a move, rad, up to MAX_STEP
            """
        @max_step.setter
        def max_step(self, arg0: typing.SupportsFloat | typing.SupportsIndex) -> None:
            ...
    class Check:
        """
        A pose's answer.
        """
        def __bool__(self) -> bool:
            """
            ok()
            """
        def __init__(self) -> None:
            """
            A refusal (Reason.Invalid), until a workspace answers.
            """
        def __repr__(self) -> str:
            ...
        def ok(self) -> bool:
            """
            Whether it is allowed.
            """
        @property
        def limit(self) -> int:
            """
            which of the limits, for Reason.Limit
            """
        @property
        def margin(self) -> float:
            """
            how far outside it is, < 0, in that limit's unit; 0 inside or when not known
            """
        @property
        def reason(self) -> linkage.Reason:
            """
            what refused it
            """
    class Move:
        """
        A move's answer.
        """
        def __bool__(self) -> bool:
            """
            ok()
            """
        def __init__(self) -> None:
            """
            A refusal (Reason.Invalid), until a workspace answers.
            """
        def __repr__(self) -> str:
            ...
        def ok(self) -> bool:
            """
            Whether all of it is allowed.
            """
        @property
        def check(self) -> FourBarWorkspacef.Check:
            """
            whether all of it is allowed, or what stops it; Reason.Returning for one that starts outside and ends outside, nearer
            """
        @property
        def fraction(self) -> float:
            """
            how far along it is allowed, 0 to 1
            """
        @property
        def inside(self) -> bool:
            """
            whether every pose of it is inside: False for a move that starts outside and heads back in
            """
        @property
        def pose(self) -> FourBarf.Pose:
            """
            the pose there
            """
    MAX_LIMITS: typing.ClassVar[int] = 32
    MAX_STEP: typing.ClassVar[float] = 0.09000000357627869
    def __init__(self, linkage: FourBarf, config: FourBarWorkspacef.Config) -> None:
        """
        The workspace of a machine; when the limits are not usable (see is_valid()) every pose is refused.
        """
    def __repr__(self) -> str:
        ...
    def check(self, pose: FourBarf.Pose) -> FourBarWorkspacef.Check:
        """
        Whether a pose is in the workspace: ok(), or the first limit it is outside.
        """
    def check_move(self, start: FourBarf.Pose, end: FourBarf.Pose) -> FourBarWorkspacef.Move:
        """
        Check the way between two poses with the joints moving together. A move that starts outside a limit may go on while it never gets further out, and may end still outside (Reason.Returning).
        """
    def describe(self, check: FourBarWorkspacef.Check) -> str:
        """
        What an answer says: the limit's name, or what else refused it.
        """
    def frame(self, pose: FourBarf.Pose, body: linkage.Body) -> linkage.Framef:
        """
        Where a body of the linkage is in a pose; not finite for one it does not have.
        """
    def inverse(self, axis: tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex], value: typing.SupportsFloat | typing.SupportsIndex) -> FourBarf.Pose | None:
        """
        The pose in the workspace whose tool has a coordinate along an axis; None when there is none, or more than one.
        """
    def is_valid(self) -> bool:
        """
        Whether the linkage and every limit are usable; problem says what is not.
        """
    def margin(self, limit: typing.SupportsInt | typing.SupportsIndex, pose: FourBarf.Pose) -> float:
        """
        How far inside one limit a pose is (its keep taken off, the joint error at its worst), < 0 outside; nan when there is no such limit.
        """
    @property
    def config(self) -> FourBarWorkspacef.Config:
        """
        The limits (a copy).
        """
    @property
    def problem(self) -> str:
        """
        What makes it not valid: the name of the first limit that is not usable, or what else is wrong; empty when it is valid.
        """
def angle_difference(from_angle: typing.SupportsFloat | typing.SupportsIndex, to_angle: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    The shortest turn from one angle to another, in [-pi, pi].
    """
def cube(f: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    *
     * @brief Simple cube of the input.
     * @param f Value to cube.
     * @return The cube of f (f*f*f).
    """
def deg_to_rad(degrees: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    *
     * @brief Convert degrees to radians
     * @param degrees Angle in degrees
     * @return Angle in radians
    """
def dscp_to_tos(dscp: Dscp) -> int:
    """
    / @brief Convert a DSCP code point to the IP TOS / Traffic Class byte value
    /        that carries it (DSCP occupies the upper 6 bits - RFC 2474).
    / @param dscp The code point to convert.
    / @return The TOS byte value (dscp << 2), e.g. Dscp::Ef -> 184 (0xB8).
    """
def fast_cos(angle: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    *
     * @brief Fast approximation of cos(angle) (radians).
     * @note \\p Angle must be in the range [0, 2PI].
     * @param angle Angle in radians [0, 2*PI]
     * @return Approximation of cos(value)
    """
def fast_inv_sqrt(value: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    *
     * @brief Fast inverse square root approximation.
     * @note Using https://reprap.org/forum/read.php?147,219210 and
     *       https://en.wikipedia.org/wiki/Fast_inverse_square_root
     * @param value Value to take the inverse square root of.
     * @return Approximation of the inverse square root of value.
    """
def fast_ln(x: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    *
     * @brief fast natural log function, ln(x).
     * @note This speed hack comes from:
     *   https://gist.github.com/LingDong-/7e4c4cae5cbbc44400a05fba65f06f23
     * @param x Value to take the natural log of.
     * @return ln(x)
    """
def fast_sin(angle: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    *
     * @brief Fast approximation of sin(angle) (radians).
     * @note \\p Angle must be in the range [0, 2PI].
     * @param angle Angle in radians [0, 2*PI]
     * @return Approximation of sin(value)
    """
def inv_lerp(a: typing.SupportsFloat | typing.SupportsIndex, b: typing.SupportsFloat | typing.SupportsIndex, v: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    *
     * @brief Compute the inverse lerped value.
     * @param a First value (usually the lower of the two).
     * @param b Second value (usually the higher of the two).
     * @param v Value to inverse lerp (usually a value between a and b).
     * @return Inverse lerp value, the factor of v between a and b in the range [0,
     *         1] if v is between a and b, 0 if v == a, or 1 if v == b. If a == b,
     *         0 is returned. If v is outside the range [a, b], the value is
     *         extrapolated linearly (i.e. if v < a, the value is less than 0, if v
     *         > b, the value is greater than 1).
    """
def lerp(a: typing.SupportsFloat | typing.SupportsIndex, b: typing.SupportsFloat | typing.SupportsIndex, t: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    *
     * @brief Linear interpolation between two values.
     * @param a First value.
     * @param b Second value.
     * @param t Interpolation factor in the range [0, 1].
     * @return Linear interpolation between a and b.
    """
def odrive_crc16(data: bytes, init: typing.SupportsInt | typing.SupportsIndex = 4919) -> int:
    """
    ODrive legacy CRC-16 (poly 0x3d65). init=0x1337 for packet/stream use; pass init=1 (PROTOCOL_VERSION) to compute a json_crc.
    """
def odrive_crc8(data: bytes, init: typing.SupportsInt | typing.SupportsIndex = 66) -> int:
    """
    ODrive/fibre stream CRC-8 (poly 0x37, init 0x42).
    """
def odrive_stream_frame(packet: bytes) -> bytes:
    """
    Wrap one packet (< 128 bytes) in the fibre UART stream framing (sync, len, crc8, packet, crc16-BE). Returns b'' if the packet is too large.
    """
def piecewise_linear(points: list[tuple[typing.SupportsFloat | typing.SupportsIndex, typing.SupportsFloat | typing.SupportsIndex]], x: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    *
     * @brief Compute the piecewise linear interpolation between a set of points.
     * @param points Vector of points to interpolate between. The vector should be
     *               sorted by the first value in the pair. The first value in the
     *               pair is the x value and the second value is the y value. The x
     *               values should be unique. The function will interpolate between
     *               the points using linear interpolation. If x is less than the
     *               first x value, the first y value is returned. If x is greater
     *               than the last x value, the last y value is returned. If x is
     *               between two x values, the y value is interpolated between the
     *               two y values.
     * @param x Value to interpolate at. Should be a value from the first
     *          distribution of the points (the domain). If x is outside the domain
     *          of the points, the value returned will be clamped to the first or
     *          last y value.
     * @return Interpolated value at x.
    """
def rad_to_deg(radians: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    *
     * @brief Convert radians to degrees
     * @param radians Angle in radians
     * @return Angle in degrees
    """
def round(x: typing.SupportsFloat | typing.SupportsIndex) -> int:
    """
    *
     * @brief Round x to the nearest integer.
     * @param x Floating point value to be rounded.
     * @return Nearest integer to x.
    """
@typing.overload
def sgn(x: typing.SupportsInt | typing.SupportsIndex) -> int:
    """
    *
     * @brief Get the sign of a number (+1, 0, or -1)
     * @param x Value to get the sign of
     * @return Sign of x: -1 if x < 0, 0 if x == 0, or +1 if x > 0
    """
@typing.overload
def sgn(x: typing.SupportsFloat | typing.SupportsIndex) -> int:
    """
    *
     * @brief Get the sign of a number (+1, 0, or -1)
     * @param x Value to get the sign of
     * @return Sign of x: -1 if x < 0, 0 if x == 0, or +1 if x > 0
    """
def square(f: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    *
     * @brief Simple square of the input.
     * @param f Value to square.
     * @return The square of f (f*f).
    """
def unwrap_angle(angle: typing.SupportsFloat | typing.SupportsIndex, reference: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    The angle, moved by whole turns to within pi of the reference (continuous tracking).
    """
def wrap_angle(angle: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    An angle wrapped to [-pi, pi].
    """
def wrap_angle_positive(angle: typing.SupportsFloat | typing.SupportsIndex) -> float:
    """
    An angle wrapped to [0, 2 pi).
    """
__version__: str
