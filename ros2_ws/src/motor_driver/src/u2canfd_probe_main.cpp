#include <motor_driver/motor_driver.hpp>

#include <usb_canfd_driver/usb_class.h>

#include <cstdint>
#include <iostream>
#include <optional>
#include <string>

namespace
{

struct ProbeOptions
{
  bool open_device{false};
  uint32_t nominal_baud_rate{1000000};
  uint32_t data_baud_rate{5000000};
  std::string serial_number;
};

void print_usage()
{
  std::cout
    << "Usage:\n"
    << "  ros2 run motor_driver u2canfd_probe\n"
    << "  ros2 run motor_driver u2canfd_probe --open --serial <serial>\n"
    << "Options:\n"
    << "  --open               Open the selected device and test libusb access.\n"
    << "  --serial <serial>    Device serial number. If omitted and only one device exists,\n"
    << "                       the tool selects it automatically.\n"
    << "  --nom-baud <value>   CAN nominal baud rate. Default: 1000000.\n"
    << "  --dat-baud <value>   CAN data baud rate. Default: 5000000.\n"
    << "  --help               Show this message.\n";
}

std::optional<ProbeOptions> parse_options(int argc, char ** argv)
{
  ProbeOptions options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help") {
      print_usage();
      return std::nullopt;
    }
    if (arg == "--open") {
      options.open_device = true;
      continue;
    }
    if (arg == "--serial" && i + 1 < argc) {
      options.serial_number = argv[++i];
      continue;
    }
    if (arg == "--nom-baud" && i + 1 < argc) {
      options.nominal_baud_rate = static_cast<uint32_t>(std::stoul(argv[++i]));
      continue;
    }
    if (arg == "--dat-baud" && i + 1 < argc) {
      options.data_baud_rate = static_cast<uint32_t>(std::stoul(argv[++i]));
      continue;
    }

    std::cerr << "Unknown or incomplete argument: " << arg << '\n';
    print_usage();
    return std::nullopt;
  }

  return options;
}

int print_device_list()
{
  std::string message;
  const auto devices = motor_driver::list_u2canfd_devices(message);
  std::cout << message << '\n';
  for (size_t i = 0; i < devices.size(); ++i) {
    const auto & device = devices[i];
    std::cout
      << '[' << i << "] "
      << "bus=" << static_cast<int>(device.bus_number)
      << " address=" << static_cast<int>(device.device_address)
      << " vid=0x" << std::hex << device.vendor_id
      << " pid=0x" << device.product_id << std::dec
      << " sn=" << (device.serial_number.empty() ? "[no-serial]" : device.serial_number)
      << '\n';
  }
  if (!devices.empty()) {
    const bool has_missing_serial = std::any_of(
      devices.begin(),
      devices.end(),
      [](const motor_driver::U2CanFdDeviceInfo & device) {
        return device.serial_number.empty();
      });
    if (has_missing_serial) {
      std::cout
        << "warning: at least one device did not expose a serial number. "
        << "Please configure the udev rule for VID 34b7 / PID 6877, replug the device, "
        << "and run this command again.\n";
    }
  }
  return devices.empty() ? 1 : 0;
}

int open_selected_device(const ProbeOptions & options)
{
  std::string message;
  const auto resolved_serial = motor_driver::resolve_u2canfd_serial(options.serial_number, message);
  if (!resolved_serial.has_value()) {
    std::cerr << message << '\n';
    return 1;
  }

  usb_class device(
    options.nominal_baud_rate,
    options.data_baud_rate,
    resolved_serial.value());

  if (device.getDeviceHandle() == nullptr) {
    if (resolved_serial->empty()) {
      std::cerr << "open failed for the only detected U2CANFD device without serial number\n";
    } else {
      std::cerr << "open failed for serial " << resolved_serial.value() << '\n';
    }
    return 1;
  }

  std::cout << "open success: ";
  if (resolved_serial->empty()) {
    std::cout << "serial=[no-serial-single-device]";
  } else {
    std::cout << "serial=" << resolved_serial.value();
  }
  std::cout
    << " nom_baud=" << options.nominal_baud_rate
    << " dat_baud=" << options.data_baud_rate << '\n';
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    const auto options = parse_options(argc, argv);
    if (!options.has_value()) {
      return 0;
    }

    if (!options->open_device) {
      return print_device_list();
    }

    return open_selected_device(options.value());
  } catch (const std::exception & exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
