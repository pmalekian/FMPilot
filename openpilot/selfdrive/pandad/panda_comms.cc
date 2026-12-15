// FM Pilot: USB comms for an external panda (the red panda of the dual-intercept harness).
// Restored from openpilot's selfdrive/pandad/panda_comms.cc as it was before
// "pandad: remove multi-panda + USB support" (#37217, Feb 2026), MIT licensed, with changes:
// - finite timeouts instead of libusb's "wait forever" (0)
// - a bounded number of retries instead of retrying until the device is gone
// so a misbehaving USB link can only stall the external panda's own thread, never the internal panda.

#include "selfdrive/pandad/panda_comms.h"

#include <libusb-1.0/libusb.h>

#include <iterator>
#include <memory>
#include <stdexcept>

#include "common/swaglog.h"

namespace {

// comma's USB vendor id, and the older one firmware from before Dec 2024 still uses (an outdated red panda shows up
// with it until pandad.py flashes it)
constexpr uint16_t PANDA_USB_VID = 0x3801;
constexpr uint16_t PANDA_USB_VID_OLD = 0xbbaa;
constexpr uint16_t PANDA_USB_PID = 0xddcc;

bool is_panda(const libusb_device_descriptor &desc) {
  return (desc.idVendor == PANDA_USB_VID || desc.idVendor == PANDA_USB_VID_OLD) && desc.idProduct == PANDA_USB_PID;
}

constexpr unsigned int USB_CONTROL_TIMEOUT_MS = 100;
constexpr unsigned int USB_BULK_READ_TIMEOUT_MS = 10;
constexpr unsigned int USB_BULK_WRITE_TIMEOUT_MS = 5;
constexpr int USB_MAX_RETRIES = 3;

unsigned int or_default(unsigned int timeout, unsigned int fallback) {
  return timeout == 0 ? fallback : timeout;
}

libusb_context *init_usb_ctx() {
  libusb_context *context = nullptr;
  int err = libusb_init(&context);
  if (err != 0) {
    LOGE("libusb initialization error");
    return nullptr;
  }
  libusb_set_option(context, LIBUSB_OPTION_LOG_LEVEL, LIBUSB_LOG_LEVEL_INFO);
  return context;
}

}  // namespace

PandaUsbHandle::PandaUsbHandle(std::string serial) {
  ssize_t num_devices;
  libusb_device **dev_list = nullptr;
  int err = 0;
  ctx = init_usb_ctx();
  if (!ctx) { goto fail; }

  // connect by serial
  num_devices = libusb_get_device_list(ctx, &dev_list);
  if (num_devices < 0) { goto fail; }
  for (ssize_t i = 0; i < num_devices; ++i) {
    libusb_device_descriptor desc;
    libusb_get_device_descriptor(dev_list[i], &desc);
    if (is_panda(desc)) {
      int ret = libusb_open(dev_list[i], &dev_handle);
      if (dev_handle == nullptr || ret < 0) {  // another panda that is busy: keep looking
        dev_handle = nullptr;
        continue;
      }

      unsigned char desc_serial[26] = { 0 };
      ret = libusb_get_string_descriptor_ascii(dev_handle, desc.iSerialNumber, desc_serial, std::size(desc_serial));
      if (ret < 0) {
        libusb_close(dev_handle);
        dev_handle = nullptr;
        continue;
      }

      hw_serial = std::string((char *)desc_serial, ret);
      if (serial.empty() || serial == hw_serial) {
        break;
      }
      libusb_close(dev_handle);
      dev_handle = nullptr;
    }
  }
  if (dev_handle == nullptr) goto fail;
  libusb_free_device_list(dev_list, 1);
  dev_list = nullptr;

  if (libusb_kernel_driver_active(dev_handle, 0) == 1) {
    libusb_detach_kernel_driver(dev_handle, 0);
  }

  err = libusb_set_configuration(dev_handle, 1);
  if (err != 0) { goto fail; }

  err = libusb_claim_interface(dev_handle, 0);
  if (err != 0) { goto fail; }

  return;

fail:
  if (dev_list != nullptr) {
    libusb_free_device_list(dev_list, 1);
  }
  cleanup();
  throw std::runtime_error("Error connecting to panda over USB");
}

PandaUsbHandle::~PandaUsbHandle() {
  std::lock_guard lk(hw_lock);
  cleanup();
  connected_ = false;
}

void PandaUsbHandle::cleanup() {
  if (dev_handle) {
    libusb_release_interface(dev_handle, 0);
    libusb_close(dev_handle);
    dev_handle = nullptr;
  }

  if (ctx) {
    libusb_exit(ctx);
    ctx = nullptr;
  }
}

std::vector<std::string> PandaUsbHandle::list() {
  static std::unique_ptr<libusb_context, decltype(&libusb_exit)> context(init_usb_ctx(), libusb_exit);
  ssize_t num_devices;
  libusb_device **dev_list = nullptr;
  std::vector<std::string> serials;
  if (!context) { return serials; }

  num_devices = libusb_get_device_list(context.get(), &dev_list);
  if (num_devices < 0) {
    LOGE("libusb can't get device list");
    goto finish;
  }
  for (ssize_t i = 0; i < num_devices; ++i) {
    libusb_device *device = dev_list[i];
    libusb_device_descriptor desc;
    libusb_get_device_descriptor(device, &desc);
    if (is_panda(desc)) {
      libusb_device_handle *handle = nullptr;
      int ret = libusb_open(device, &handle);
      if (ret < 0) { continue; }

      unsigned char desc_serial[26] = { 0 };
      ret = libusb_get_string_descriptor_ascii(handle, desc.iSerialNumber, desc_serial, std::size(desc_serial));
      libusb_close(handle);
      if (ret < 0) { continue; }

      serials.push_back(std::string((char *)desc_serial, ret));
    }
  }

finish:
  if (dev_list != nullptr) {
    libusb_free_device_list(dev_list, 1);
  }
  return serials;
}

void PandaUsbHandle::handle_usb_issue(int err, const char func[]) {
  LOGE_100("usb error %d \"%s\" in %s", err, libusb_strerror((enum libusb_error)err), func);
  if (err == LIBUSB_ERROR_NO_DEVICE) {
    LOGE("lost connection to USB panda %s", hw_serial.c_str());
    connected_ = false;
  }
}

int PandaUsbHandle::control_write(uint8_t bRequest, uint16_t wValue, uint16_t wIndex, unsigned int timeout) {
  const uint8_t bmRequestType = LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE;
  if (!connected_) {
    return LIBUSB_ERROR_NO_DEVICE;
  }

  std::lock_guard lk(hw_lock);
  int err = LIBUSB_ERROR_OTHER;
  for (int attempt = 0; attempt < USB_MAX_RETRIES && connected_; attempt++) {
    err = libusb_control_transfer(dev_handle, bmRequestType, bRequest, wValue, wIndex, nullptr, 0, or_default(timeout, USB_CONTROL_TIMEOUT_MS));
    if (err >= 0) break;
    handle_usb_issue(err, __func__);
  }
  return err;
}

int PandaUsbHandle::control_read(uint8_t bRequest, uint16_t wValue, uint16_t wIndex, unsigned char *data, uint16_t wLength, unsigned int timeout) {
  const uint8_t bmRequestType = LIBUSB_ENDPOINT_IN | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE;
  if (!connected_) {
    return LIBUSB_ERROR_NO_DEVICE;
  }

  std::lock_guard lk(hw_lock);
  int err = LIBUSB_ERROR_OTHER;
  for (int attempt = 0; attempt < USB_MAX_RETRIES && connected_; attempt++) {
    err = libusb_control_transfer(dev_handle, bmRequestType, bRequest, wValue, wIndex, data, wLength, or_default(timeout, USB_CONTROL_TIMEOUT_MS));
    if (err >= 0) break;
    handle_usb_issue(err, __func__);
  }
  return err;
}

int PandaUsbHandle::bulk_write(unsigned char endpoint, unsigned char* data, int length, unsigned int timeout) {
  int transferred = 0;
  if (!connected_) {
    return 0;
  }

  std::lock_guard lk(hw_lock);
  for (int attempt = 0; attempt < USB_MAX_RETRIES && connected_; attempt++) {
    // If the panda's receive buffer is full it NAKs and libusb retries until the timeout; the messages are then dropped
    int err = libusb_bulk_transfer(dev_handle, endpoint, data, length, &transferred, or_default(timeout, USB_BULK_WRITE_TIMEOUT_MS));
    if (err == LIBUSB_ERROR_TIMEOUT) {
      LOGE_100("USB panda transmit buffer full");
      break;
    } else if (err == 0) {
      break;  // like the original: a short write is not resent, that would duplicate the frames that did go out
    }
    handle_usb_issue(err, __func__);
  }
  return transferred;
}

int PandaUsbHandle::bulk_read(unsigned char endpoint, unsigned char* data, int length, unsigned int timeout) {
  int transferred = 0;
  if (!connected_) {
    return 0;
  }

  std::lock_guard lk(hw_lock);
  for (int attempt = 0; attempt < USB_MAX_RETRIES && connected_; attempt++) {
    int err = libusb_bulk_transfer(dev_handle, endpoint, data, length, &transferred, or_default(timeout, USB_BULK_READ_TIMEOUT_MS));
    if (err == 0 || err == LIBUSB_ERROR_TIMEOUT) {
      break;  // a timeout is fine, whatever arrived is in transferred
    } else if (err == LIBUSB_ERROR_OVERFLOW) {
      LOGE_100("USB panda overflow got 0x%x", transferred);
      break;
    }
    handle_usb_issue(err, __func__);
  }
  return transferred;
}
