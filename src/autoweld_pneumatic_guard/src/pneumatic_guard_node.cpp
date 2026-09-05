#include "autoweld_pneumatic_guard/pneumatic_protocol.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace autoweld_pneumatic_guard
{
namespace
{

constexpr char kDefaultPort[] = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0";

class FileDescriptor
{
public:
  explicit FileDescriptor(const int value)
  : value_(value)
  {
  }

  ~FileDescriptor()
  {
    if (value_ >= 0) {
      (void)::close(value_);
    }
  }

  FileDescriptor(const FileDescriptor &) = delete;
  FileDescriptor & operator=(const FileDescriptor &) = delete;

  int get() const
  {
    return value_;
  }

private:
  int value_;
};

std::runtime_error system_error(const std::string & operation)
{
  return std::runtime_error(operation + ": " + std::strerror(errno));
}

rcl_interfaces::msg::ParameterDescriptor read_only_parameter(const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  descriptor.read_only = true;
  return descriptor;
}

void configure_9600_8n1(const int fd)
{
  termios options{};
  if (::tcgetattr(fd, &options) != 0) {
    throw system_error("tcgetattr failed");
  }

  ::cfmakeraw(&options);
  options.c_cflag &= static_cast<tcflag_t>(~(CSIZE | PARENB | CSTOPB));
  options.c_cflag |= static_cast<tcflag_t>(CS8 | CLOCAL | CREAD);
#ifdef CRTSCTS
  options.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
#endif
  options.c_iflag &= static_cast<tcflag_t>(~(IXON | IXOFF | IXANY));
  options.c_cc[VMIN] = 0;
  options.c_cc[VTIME] = 0;

  if (::cfsetispeed(&options, B9600) != 0 || ::cfsetospeed(&options, B9600) != 0) {
    throw system_error("setting baud rate failed");
  }
  if (::tcsetattr(fd, TCSANOW, &options) != 0) {
    throw system_error("tcsetattr failed");
  }
}

void write_all(const int fd, const SerialFrame & frame)
{
  std::size_t written = 0;
  while (written < frame.size()) {
    const ssize_t result = ::write(fd, frame.data() + written, frame.size() - written);
    if (result > 0) {
      written += static_cast<std::size_t>(result);
      continue;
    }
    if (result < 0 && errno == EINTR) {
      continue;
    }
    if (result == 0) {
      throw std::runtime_error("serial write returned zero bytes");
    }
    throw system_error("serial write failed");
  }

  if (::tcdrain(fd) != 0) {
    throw system_error("tcdrain failed");
  }
}

SerialFrame read_frame(const int fd, const std::chrono::milliseconds timeout)
{
  SerialFrame response{};
  std::size_t received = 0;
  const auto deadline = std::chrono::steady_clock::now() + timeout;

  while (received < response.size()) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    if (remaining.count() <= 0) {
      throw std::runtime_error("serial response timeout");
    }

    pollfd descriptor{};
    descriptor.fd = fd;
    descriptor.events = POLLIN;
    const int poll_result = ::poll(&descriptor, 1, static_cast<int>(remaining.count()));
    if (poll_result == 0) {
      throw std::runtime_error("serial response timeout");
    }
    if (poll_result < 0) {
      if (errno == EINTR) {
        continue;
      }
      throw system_error("serial poll failed");
    }
    if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      throw std::runtime_error("serial device reported an error");
    }

    const ssize_t result = ::read(
      fd, response.data() + received, response.size() - received);
    if (result > 0) {
      received += static_cast<std::size_t>(result);
      continue;
    }
    if (result < 0 && (errno == EINTR || errno == EAGAIN)) {
      continue;
    }
    if (result < 0) {
      throw system_error("serial read failed");
    }
    throw std::runtime_error("serial device returned no data after becoming readable");
  }

  return response;
}

SerialFrame transact(
  const std::string & port, const SerialFrame & request,
  const std::chrono::milliseconds timeout)
{
  const int raw_fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (raw_fd < 0) {
    throw system_error("opening serial port " + port + " failed");
  }
  const FileDescriptor fd(raw_fd);

  configure_9600_8n1(fd.get());
  if (::tcflush(fd.get(), TCIOFLUSH) != 0) {
    throw system_error("tcflush failed");
  }
  write_all(fd.get(), request);
  return read_frame(fd.get(), timeout);
}

}  // namespace

class PneumaticGuardNode : public rclcpp::Node
{
public:
  PneumaticGuardNode()
  : Node("pneumatic_guard_node")
  {
    port_ = declare_parameter<std::string>(
      "port", kDefaultPort,
      read_only_parameter("Absolute serial device path; /dev/serial/by-id is preferred"));
    const int baud_rate = declare_parameter<int>(
      "baud_rate", 9600, read_only_parameter("Fixed relay protocol baud rate"));
    const int timeout_ms = declare_parameter<int>(
      "response_timeout_ms", 500,
      read_only_parameter("Maximum time to receive one complete response frame"));
    dry_run_ = declare_parameter<bool>(
      "dry_run", true,
      read_only_parameter("When true, report commands without opening the serial port"));

    if (!std::filesystem::path(port_).is_absolute()) {
      throw std::invalid_argument("parameter 'port' must be an absolute path");
    }
    if (baud_rate != 9600) {
      throw std::invalid_argument("only baud_rate=9600 is supported by this device protocol");
    }
    if (timeout_ms <= 0 || timeout_ms > 10000) {
      throw std::invalid_argument("response_timeout_ms must be in the range 1..10000");
    }
    response_timeout_ = std::chrono::milliseconds(timeout_ms);

    if (!dry_run_) {
      validate_real_mode_port();
    }

    service_ = create_service<std_srvs::srv::SetBool>(
      "~/set_open",
      [this](
        const std_srvs::srv::SetBool::Request::SharedPtr request,
        std_srvs::srv::SetBool::Response::SharedPtr response)
      {
        handle_set_open(request->data, *response);
      });

    RCLCPP_INFO(
      get_logger(), "Pneumatic guard ready: service=~/set_open, port=%s, baud=9600",
      port_.c_str());
    if (dry_run_) {
      RCLCPP_WARN(
        get_logger(),
        "DRY-RUN MODE: service calls only print frames; the serial port will not be opened");
    } else {
      RCLCPP_WARN(
        get_logger(),
        "REAL HARDWARE MODE: service calls will write to the serial port and actuate the guard");
    }
  }

private:
  void validate_real_mode_port() const
  {
    std::error_code error;
    const std::filesystem::file_status status = std::filesystem::status(port_, error);
    if (error) {
      throw std::runtime_error(
              "cannot access serial port " + port_ + ": " + error.message());
    }
    if (!std::filesystem::is_character_file(status)) {
      throw std::runtime_error("serial port is not a character device: " + port_);
    }
    if (::access(port_.c_str(), R_OK | W_OK) != 0) {
      throw system_error("serial port is not readable and writable: " + port_);
    }
  }

  void handle_set_open(const bool open, std_srvs::srv::SetBool::Response & response)
  {
    const GuardCommand command = open ? GuardCommand::kOpen : GuardCommand::kClose;
    const SerialFrame & request = request_frame(command);
    const char * action = open ? "open" : "close";

    std::lock_guard<std::mutex> lock(command_mutex_);

    if (dry_run_) {
      response.success = true;
      response.message =
        std::string("dry-run: would ") + action + ", request=" + frame_to_hex(request);
      RCLCPP_INFO(get_logger(), "%s", response.message.c_str());
      return;
    }

    try {
      const SerialFrame received = transact(port_, request, response_timeout_);
      if (!response_matches(command, received)) {
        response.success = false;
        response.message =
          std::string("unexpected response: expected=") +
          frame_to_hex(expected_response_frame(command)) + ", received=" +
          frame_to_hex(received);
        RCLCPP_ERROR(get_logger(), "%s", response.message.c_str());
        return;
      }

      response.success = true;
      response.message =
        std::string("guard ") + action + " command acknowledged: " + frame_to_hex(received);
      RCLCPP_INFO(get_logger(), "%s", response.message.c_str());
    } catch (const std::exception & error) {
      response.success = false;
      response.message = std::string("serial command failed: ") + error.what();
      RCLCPP_ERROR(get_logger(), "%s", response.message.c_str());
    }
  }

  std::string port_;
  bool dry_run_{true};
  std::chrono::milliseconds response_timeout_{500};
  std::mutex command_mutex_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service_;
};

}  // namespace autoweld_pneumatic_guard

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<autoweld_pneumatic_guard::PneumaticGuardNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("pneumatic_guard_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
