#include <motor_driver/motor_driver.hpp>

#include <libusb-1.0/libusb.h>

#include <sstream>
#include <string>
#include <vector>

namespace motor_driver
{
namespace
{

constexpr uint16_t kDamiaoUsbVendorId = 0x34B7;
constexpr uint16_t kDamiaoUsbProductId = 0x6877;

std::string join_serial_numbers(const std::vector<U2CanFdDeviceInfo> & devices)
{
  std::ostringstream stream;
  for (size_t i = 0; i < devices.size(); ++i) {
    if (i > 0) {
      stream << ", ";
    }

    if (devices[i].serial_number.empty()) {
      stream << "[no-serial@" << static_cast<int>(devices[i].bus_number) << ':'
             << static_cast<int>(devices[i].device_address) << ']';
    } else {
      stream << devices[i].serial_number;
    }
  }
  return stream.str();
}

}  // namespace

std::vector<U2CanFdDeviceInfo> list_u2canfd_devices(std::string & message)
{
  libusb_context * context = nullptr;
  const int init_result = libusb_init(&context);
  if (init_result != LIBUSB_SUCCESS) {
    message = "libusb_init failed: " + std::string(libusb_error_name(init_result));
    return {};
  }

  libusb_device ** devices = nullptr;
  const ssize_t device_count = libusb_get_device_list(context, &devices);
  if (device_count < 0) {
    message = "libusb_get_device_list failed: " + std::string(libusb_error_name(device_count));
    libusb_exit(context);
    return {};
  }

  std::vector<U2CanFdDeviceInfo> result;
  for (ssize_t i = 0; i < device_count; ++i) {
    libusb_device * device = devices[i];
    libusb_device_descriptor descriptor{};
    const int descriptor_result = libusb_get_device_descriptor(device, &descriptor);
    if (descriptor_result != LIBUSB_SUCCESS) {
      continue;
    }

    if (descriptor.idVendor != kDamiaoUsbVendorId || descriptor.idProduct != kDamiaoUsbProductId) {
      continue;
    }

    U2CanFdDeviceInfo info;
    info.vendor_id = descriptor.idVendor;
    info.product_id = descriptor.idProduct;
    info.bus_number = libusb_get_bus_number(device);
    info.device_address = libusb_get_device_address(device);

    libusb_device_handle * handle = nullptr;
    const int open_result = libusb_open(device, &handle);
    if (open_result == LIBUSB_SUCCESS && handle != nullptr) {
      if (descriptor.iSerialNumber > 0) {
        unsigned char serial_buffer[256] = {0};
        const int serial_result = libusb_get_string_descriptor_ascii(
          handle,
          descriptor.iSerialNumber,
          serial_buffer,
          sizeof(serial_buffer));
        if (serial_result > 0) {
          info.serial_number.assign(
            reinterpret_cast<const char *>(serial_buffer),
            static_cast<size_t>(serial_result));
        }
      }
      libusb_close(handle);
    }

    result.push_back(info);
  }

  libusb_free_device_list(devices, 1);
  libusb_exit(context);

  if (result.empty()) {
    message = "no Damiao U2CANFD device found";
  } else {
    message = "found " + std::to_string(result.size()) + " Damiao U2CANFD device(s)";
  }

  return result;
}

std::optional<std::string> resolve_u2canfd_serial(
  const std::string & requested_serial,
  std::string & message)
{
  const auto devices = list_u2canfd_devices(message);
  if (devices.empty()) {
    return std::nullopt;
  }

  if (!requested_serial.empty()) {
    for (const auto & device : devices) {
      if (device.serial_number == requested_serial) {
        message = "matched requested U2CANFD serial number";
        return requested_serial;
      }
    }

    message =
      "requested canfd device serial number not found: " + requested_serial +
      "; available: " + join_serial_numbers(devices);
    return std::nullopt;
  }

  if (devices.size() == 1 && !devices.front().serial_number.empty()) {
    message = "selected the only available U2CANFD device";
    return devices.front().serial_number;
  }

  if (devices.size() == 1) {
    message =
      "found one U2CANFD device but no serial number was read; please check the udev rule "
      "for VID 34b7 / PID 6877, replug the device, and run u2canfd_probe again";
    return std::nullopt;
  }

  message =
    "multiple U2CANFD devices found, please set canfd/dev_sn explicitly: " +
    join_serial_numbers(devices);
  return std::nullopt;
}

}  // namespace motor_driver
