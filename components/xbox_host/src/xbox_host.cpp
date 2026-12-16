#include "xbox_host.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <thread>

#include <esp_err.h>

#include "usb/usb_helpers.h"

using namespace espp;

namespace {
// An ASCII rendering of a USB string descriptor (UTF-16LE); empty for none.
std::string to_ascii(const usb_str_desc_t *d) {
  std::string s;
  if (d == nullptr || d->bLength < 2)
    return s;
  const int n = (d->bLength - 2) / 2;
  for (int i = 0; i < n; i++) {
    const uint16_t c = d->wData[i];
    s += c >= 0x20 && c < 0x7F ? static_cast<char>(c) : '?';
  }
  return s;
}

std::error_code make_ec(esp_err_t err) {
  switch (err) {
  case ESP_OK:
    return {};
  case ESP_ERR_INVALID_STATE:
    return std::make_error_code(std::errc::operation_not_permitted);
  case ESP_ERR_NO_MEM:
    return std::make_error_code(std::errc::not_enough_memory);
  case ESP_ERR_INVALID_ARG:
    return std::make_error_code(std::errc::invalid_argument);
  case ESP_ERR_TIMEOUT:
    return std::make_error_code(std::errc::timed_out);
  default:
    return std::make_error_code(std::errc::io_error);
  }
}

bool same_state(const GamepadState &a, const GamepadState &b) {
  return a.buttons == b.buttons && a.axes == b.axes;
}

// Xbox Series controllers (they have a Share button): Microsoft's wired PIDs
bool is_series_controller(uint16_t vid, uint16_t pid) {
  return vid == 0x045E && (pid == 0x0B12 || pid == 0x0B13);
}
// controllers that need the extra power packet to start after they were last
// used over Bluetooth: the Xbox One S and the Elite Series 2
bool needs_extra_power_on(uint16_t vid, uint16_t pid) {
  return vid == 0x045E && (pid == 0x02EA || pid == 0x0B00 || pid == 0x0B05 || pid == 0x0B12);
}
} // namespace

// ---- Controller --------------------------------------------------------------

GamepadState XboxHost::Controller::state() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return state_;
}

bool XboxHost::Controller::set_rumble(const RumbleState &rumble) {
  if (info_.protocol == Protocol::XInput) {
    const auto r = xinput::rumble_report(xbox::to_xinput_rumble(rumble));
    return queue_output({r.begin(), r.end()}, /*is_rumble=*/true);
  }
  const auto levels = xbox::to_gip_rumble(rumble);
  uint8_t seq = 0;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    seq = sequence_.next();
  }
  const auto r =
      gip::rumble(seq, levels.left_trigger, levels.right_trigger, levels.strong, levels.weak);
  return queue_output({r.begin(), r.end()}, /*is_rumble=*/true);
}

bool XboxHost::Controller::set_player(int player) {
  if (gone_.load())
    return false;
  player_ = player;
  if (info_.protocol != Protocol::XInput)
    return true; // GIP has no player LEDs
  const auto r = xinput::led_report(xinput::player_led(player));
  return queue_output({r.begin(), r.end()}, /*is_rumble=*/false);
}

bool XboxHost::Controller::queue_output(std::vector<uint8_t> data, bool is_rumble) {
  std::lock_guard<std::mutex> lk(mutex_);
  if (gone_.load() || closing_ || out_transfer_ == nullptr)
    return false;
  if (data.size() > out_transfer_->data_buffer_size)
    return false;
  if (is_rumble)
    pending_rumble_ = std::move(data); // only the latest rumble matters
  else
    out_queue_.push_back(std::move(data));
  if (!out_busy_)
    submit_next_output_locked();
  return true;
}

void XboxHost::Controller::submit_next_output_locked() {
  std::vector<uint8_t> data;
  if (!out_queue_.empty()) {
    data = std::move(out_queue_.front());
    out_queue_.pop_front();
  } else if (pending_rumble_) {
    data = std::move(*pending_rumble_);
    pending_rumble_.reset();
  } else {
    return;
  }
  std::memcpy(out_transfer_->data_buffer, data.data(), data.size());
  out_transfer_->num_bytes = static_cast<int>(data.size());
  const esp_err_t err = usb_host_transfer_submit(out_transfer_);
  if (err == ESP_OK)
    out_busy_ = true;
  else
    host_.logger_.warn("{:04x}:{:04x}: output submit failed: {}", info_.vid, info_.pid,
                       esp_err_to_name(err));
}

// ---- XboxHost ----------------------------------------------------------------

XboxHost::XboxHost(const Config &config)
    : BaseComponent("XboxHost", config.log_level)
    , config_(config) {}

XboxHost::~XboxHost() {
  if (!initialized_.load())
    return;
  // Retry a few times: a controller whose transfers are slow to come back only
  // delays the release.
  std::error_code ec;
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (deinitialize(ec))
      return;
  }
  // The USB Host Library still holds this object as the client's callback
  // argument and the controllers' transfers point at them: freeing it would be
  // a silent use-after-free on the next event. Fail loudly instead (as
  // espp::UsbHost does).
  logger_.error("controllers could not be released ({}); aborting rather than freeing an "
                "object the USB Host Library still references",
                ec.message());
  abort();
}

bool XboxHost::initialize(std::error_code &ec) {
  if (initialized_.load()) {
    if (stopping_.load()) {
      // A deinitialize() timed out and its task is still releasing the
      // controllers: it opens no new ones, so reporting success here would
      // leave the application waiting for controllers that never come.
      logger_.error("a timed-out deinitialize() is still releasing the controllers; retry "
                    "deinitialize() before initializing again");
      ec = std::make_error_code(std::errc::operation_in_progress);
      return false;
    }
    ec.clear();
    return true;
  }
  usb_host_client_config_t client_config = {};
  client_config.is_synchronous = false;
  client_config.max_num_event_msg = 8;
  client_config.async.client_event_callback = &XboxHost::client_event_cb;
  client_config.async.callback_arg = this;
  const esp_err_t err = usb_host_client_register(&client_config, &client_);
  if (err != ESP_OK) {
    logger_.error("usb_host_client_register failed: {} (is the USB Host Library installed?)",
                  esp_err_to_name(err));
    ec = make_ec(err);
    client_ = nullptr;
    return false;
  }
  stopping_ = false;
  stopped_ = false;
  deregister_failures_ = 0;
  scan_pending_ = true; // controllers attached before the client registered
  task_ = Task::make_unique({
      .callback = [this](std::mutex &, std::condition_variable &) { return task_fn(); },
      .task_config =
          {
              .name = "xbox_host",
              .stack_size_bytes = config_.task_stack_size,
              .priority = config_.task_priority,
              .core_id = config_.task_core_id,
              .stack_alloc_caps = config_.task_stack_alloc_caps,
          },
      .log_level = Logger::Verbosity::WARN,
  });
  if (!task_->start()) {
    logger_.error("could not start the task");
    usb_host_client_deregister(client_);
    client_ = nullptr;
    task_.reset();
    ec = std::make_error_code(std::errc::resource_unavailable_try_again);
    return false;
  }
  initialized_ = true;
  ec.clear();
  return true;
}

bool XboxHost::deinitialize(std::error_code &ec) {
  if (!initialized_.load()) {
    ec.clear();
    return true;
  }
  stopping_ = true;
  // the task releases every controller and deregisters the client (it polls
  // every 10 ms once stopping_ is set; the unblock wakes it from its wait)
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!stopped_.load() && std::chrono::steady_clock::now() < deadline) {
    {
      // the task deregisters (and clears) the client under this lock
      std::lock_guard<std::mutex> lk(client_mutex_);
      if (client_ != nullptr)
        usb_host_client_unblock(client_);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (!stopped_.load()) {
    // A controller's transfers have not come back yet, so the client is still
    // registered with this object as its callback argument and the transfers
    // still point at the controllers. Leave the task running (it keeps pumping
    // events and finishing the closes) and stay initialized: stopping it and
    // freeing this object would be a use-after-free on the next event. A retry
    // of deinitialize() waits again.
    logger_.error("timed out releasing the controllers / the client; retry deinitialize()");
    ec = std::make_error_code(std::errc::timed_out);
    return false;
  }
  // the task has returned true (stopped itself): join it
  if (task_)
    task_->stop();
  task_.reset();
  initialized_ = false;
  ec.clear();
  return true;
}

std::vector<std::shared_ptr<XboxHost::Controller>> XboxHost::controllers() const {
  std::lock_guard<std::mutex> lk(mutex_);
  std::vector<std::shared_ptr<Controller>> out;
  std::copy_if(controllers_.begin(), controllers_.end(), std::back_inserter(out),
               [](const auto &c) { return c->connected(); });
  return out;
}

bool XboxHost::task_fn() {
  if (scan_pending_.exchange(false))
    scan_existing();
  // Finish releasing the controllers that are closing (unplugged, or all of
  // them while stopping). This runs here, between event passes, rather than
  // in the transfer callbacks: while a callback runs, the library still marks
  // its endpoint as having a completion to hand over, and releasing the
  // interface then fails (ESP_ERR_INVALID_STATE).
  bool any_closing = false;
  {
    std::vector<std::shared_ptr<Controller>> all;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      all = controllers_;
    }
    const bool stopping = stopping_.load();
    for (const auto &c : all) {
      bool closing = false;
      {
        std::lock_guard<std::mutex> lk(c->mutex_);
        closing = c->closing_;
      }
      if (!closing && stopping) {
        begin_close(c);
        closing = true;
      }
      if (closing && !try_finish_close(c))
        any_closing = true;
    }
  }
  if (stopping_.load()) {
    bool empty = false;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      empty = controllers_.empty();
    }
    if (empty) {
      esp_err_t err = ESP_OK;
      {
        // (deinitialize() unblocks the client under this lock)
        std::lock_guard<std::mutex> lk(client_mutex_);
        err = usb_host_client_deregister(client_);
        if (err == ESP_OK)
          client_ = nullptr;
      }
      if (err == ESP_OK) {
        stopped_ = true;
        return true; // stop the task
      }
      // The library still has something of this client's (an interface
      // claimed, a device open, an event not yet handled): keep the client and
      // keep pumping, and try again on the next pass. deinitialize() does not
      // report success until this goes through.
      if (++deregister_failures_ == 1 || deregister_failures_ % 100 == 0)
        logger_.warn("usb_host_client_deregister: {} ({} attempt(s)); retrying",
                     esp_err_to_name(err), deregister_failures_);
    }
  }
  // the transfer callbacks and device events all run in here; poll while a
  // controller is still being released, so that it is retried
  usb_host_client_handle_events(client_, (stopping_.load() || any_closing) ? pdMS_TO_TICKS(10)
                                                                           : portMAX_DELAY);
  return false;
}

void XboxHost::client_event_cb(const usb_host_client_event_msg_t *msg, void *arg) {
  auto *self = static_cast<XboxHost *>(arg);
  switch (msg->event) {
  case USB_HOST_CLIENT_EVENT_NEW_DEV:
    if (!self->stopping_.load())
      self->open_device(msg->new_dev.address);
    break;
  case USB_HOST_CLIENT_EVENT_DEV_GONE:
    self->on_device_gone(msg->dev_gone.dev_hdl);
    break;
  default:
    break;
  }
}

void XboxHost::scan_existing() {
  uint8_t addresses[16] = {};
  int count = 0;
  if (usb_host_device_addr_list_fill(sizeof(addresses), addresses, &count) != ESP_OK)
    return;
  for (int i = 0; i < count; i++)
    open_device(addresses[i]);
}

int XboxHost::next_free_player() const {
  // (with mutex_ held)
  for (int p = 1; p <= 4; p++) {
    const bool used = std::any_of(controllers_.begin(), controllers_.end(), [p](const auto &c) {
      return c->connected() && c->player() == p;
    });
    if (!used)
      return p;
  }
  return 0;
}

void XboxHost::open_device(uint8_t address) {
  {
    std::lock_guard<std::mutex> lk(mutex_);
    if (std::any_of(controllers_.begin(), controllers_.end(),
                    [&](const auto &c) { return c->info_.address == address && c->connected(); }))
      return; // already ours (scanned and announced)
  }
  usb_device_handle_t dev = nullptr;
  if (usb_host_device_open(client_, address, &dev) != ESP_OK)
    return;
  const usb_device_desc_t *dev_desc = nullptr;
  const usb_config_desc_t *cfg = nullptr;
  if (usb_host_get_device_descriptor(dev, &dev_desc) != ESP_OK ||
      usb_host_get_active_config_descriptor(dev, &cfg) != ESP_OK || dev_desc == nullptr ||
      cfg == nullptr) {
    usb_host_device_close(client_, dev);
    return;
  }

  // the first X-Input / GIP interface, and its interrupt endpoints
  for (int n = 0; n < cfg->bNumInterfaces; n++) {
    int offset = 0;
    const usb_intf_desc_t *intf = usb_parse_interface_descriptor(cfg, n, 0, &offset);
    if (intf == nullptr || intf->bInterfaceClass != 0xFF)
      continue;
    Protocol protocol;
    if (intf->bInterfaceSubClass == xinput::kInterfaceSubClass &&
        intf->bInterfaceProtocol == xinput::kInterfaceProtocol)
      protocol = Protocol::XInput;
    else if (intf->bInterfaceSubClass == gip::kInterfaceSubClass &&
             intf->bInterfaceProtocol == gip::kInterfaceProtocol)
      protocol = Protocol::Gip;
    else
      continue;
    uint8_t ep_in = 0, ep_out = 0;
    uint16_t mps_in = 0, mps_out = 0;
    for (int i = 0; i < intf->bNumEndpoints; i++) {
      int ep_offset = offset;
      const usb_ep_desc_t *ep =
          usb_parse_endpoint_descriptor_by_index(intf, i, cfg->wTotalLength, &ep_offset);
      if (ep == nullptr ||
          (ep->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK) != USB_BM_ATTRIBUTES_XFER_INT)
        continue;
      const uint16_t mps = ep->wMaxPacketSize & 0x7FF;
      if (ep->bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK) {
        if (!ep_in) {
          ep_in = ep->bEndpointAddress;
          mps_in = mps;
        }
      } else if (!ep_out) {
        ep_out = ep->bEndpointAddress;
        mps_out = mps;
      }
    }
    if (!ep_in || !ep_out || mps_in == 0) {
      logger_.warn("{:04x}:{:04x}: {} interface {} without interrupt IN + OUT endpoints",
                   dev_desc->idVendor, dev_desc->idProduct, name(protocol), n);
      continue;
    }
    esp_err_t err = usb_host_interface_claim(client_, dev, static_cast<uint8_t>(n), 0);
    if (err != ESP_OK) {
      logger_.warn("{:04x}:{:04x}: could not claim interface {}: {}", dev_desc->idVendor,
                   dev_desc->idProduct, n, esp_err_to_name(err));
      continue;
    }

    auto c = std::shared_ptr<Controller>(new Controller(*this));
    c->interface_claimed_ = true;
    c->info_.vid = dev_desc->idVendor;
    c->info_.pid = dev_desc->idProduct;
    c->info_.protocol = protocol;
    c->info_.address = address;
    c->info_.interface_number = static_cast<uint8_t>(n);
    usb_device_info_t dev_info = {};
    if (usb_host_device_info(dev, &dev_info) == ESP_OK) {
      c->info_.manufacturer = to_ascii(dev_info.str_desc_manufacturer);
      c->info_.product = to_ascii(dev_info.str_desc_product);
    }
    c->device_ = dev;
    c->ep_in_ = ep_in;
    c->ep_out_ = ep_out;
    c->ep_in_mps_ = mps_in;
    c->has_share_ = protocol == Protocol::Gip && is_series_controller(c->info_.vid, c->info_.pid);
    // an IN transfer is a whole number of max-size packets
    const size_t out_size = std::max<size_t>(64, mps_out);
    if (usb_host_transfer_alloc(mps_in, 0, &c->in_transfer_) != ESP_OK ||
        usb_host_transfer_alloc(out_size, 0, &c->out_transfer_) != ESP_OK) {
      logger_.error("{:04x}:{:04x}: no memory for the transfers", c->info_.vid, c->info_.pid);
      if (c->in_transfer_)
        usb_host_transfer_free(c->in_transfer_);
      c->in_transfer_ = nullptr;
      usb_host_interface_release(client_, dev, static_cast<uint8_t>(n));
      usb_host_device_close(client_, dev);
      return;
    }
    for (auto *t : {c->in_transfer_, c->out_transfer_}) {
      t->device_handle = dev;
      t->context = c.get();
      t->timeout_ms = 0;
    }
    c->in_transfer_->bEndpointAddress = ep_in;
    c->in_transfer_->callback = &XboxHost::in_transfer_cb;
    c->in_transfer_->num_bytes = mps_in;
    c->out_transfer_->bEndpointAddress = ep_out;
    c->out_transfer_->callback = &XboxHost::out_transfer_cb;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      c->player_ = next_free_player();
      controllers_.push_back(c);
    }
    {
      std::lock_guard<std::mutex> lk(c->mutex_);
      err = usb_host_transfer_submit(c->in_transfer_);
      c->in_busy_ = err == ESP_OK;
    }
    if (err != ESP_OK)
      logger_.error("{:04x}:{:04x}: input submit failed: {}", c->info_.vid, c->info_.pid,
                    esp_err_to_name(err));

    // start it: a GIP controller is silent until powered on
    if (protocol == Protocol::Gip) {
      std::vector<std::vector<uint8_t>> start;
      {
        std::lock_guard<std::mutex> lk(c->mutex_);
        const auto on = gip::power_on(c->sequence_.next());
        start.emplace_back(on.begin(), on.end());
        if (needs_extra_power_on(c->info_.vid, c->info_.pid)) {
          const auto extra = gip::power_on_extra(c->sequence_.next());
          start.emplace_back(extra.begin(), extra.end());
        }
        const auto light = gip::led(c->sequence_.next());
        start.emplace_back(light.begin(), light.end());
      }
      for (auto &p : start)
        c->queue_output(std::move(p), false);
    } else {
      c->set_player(c->player());
    }
    logger_.info("{} controller {:04x}:{:04x} '{}' (address {}, interface {}, IN {:#04x} / OUT "
                 "{:#04x}), player {}",
                 name(protocol), c->info_.vid, c->info_.pid, c->info_.product, address, n, ep_in,
                 ep_out, c->player());
    if (config_.on_connected)
      config_.on_connected(c);
    return;
  }
  usb_host_device_close(client_, dev); // not a controller
}

void XboxHost::on_device_gone(usb_device_handle_t device) {
  std::shared_ptr<Controller> c;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    auto it = std::find_if(controllers_.begin(), controllers_.end(),
                           [&](const auto &x) { return x->device_ == device; });
    if (it != controllers_.end())
      c = *it;
  }
  if (c)
    begin_close(c);
}

void XboxHost::begin_close(const std::shared_ptr<Controller> &c) {
  const bool was_connected = !c->gone_.exchange(true);
  {
    std::lock_guard<std::mutex> lk(c->mutex_);
    c->closing_ = true;
    c->out_queue_.clear();
    c->pending_rumble_.reset();
  }
  if (was_connected) {
    logger_.info("{} controller {:04x}:{:04x} detached", name(c->info_.protocol), c->info_.vid,
                 c->info_.pid);
    if (config_.on_disconnected)
      config_.on_disconnected(c);
  }
  // retire the transfers in flight: they come back cancelled (or, for an
  // unplugged device, "no device"). For an unplugged device the halt fails
  // and the USB Host Library logs "EP command error: ESP_ERR_INVALID_STATE"
  // (as it does for ESP-IDF's own class drivers); the flush still retires them.
  for (uint8_t ep : {c->ep_in_, c->ep_out_}) {
    usb_host_endpoint_halt(c->device_, ep);
    usb_host_endpoint_flush(c->device_, ep);
  }
  try_finish_close(c);
}

bool XboxHost::try_finish_close(const std::shared_ptr<Controller> &c) {
  {
    std::lock_guard<std::mutex> lk(c->mutex_);
    if (c->in_busy_ || c->out_busy_ || c->device_ == nullptr)
      return c->device_ == nullptr;
  }
  // Two steps, each retried by a later call until it goes through (the
  // stopping task calls this on every pass): the controller stays listed --
  // so deinitialize() keeps waiting and the client is not deregistered --
  // until its device is closed.
  if (c->interface_claimed_) {
    // once: a cleared endpoint is active again, and clearing it again fails
    // (the library logs "EP command error") when the release below is retried
    if (!c->endpoints_cleared_) {
      for (uint8_t ep : {c->ep_in_, c->ep_out_})
        usb_host_endpoint_clear(c->device_, ep);
      c->endpoints_cleared_ = true;
    }
    const esp_err_t err =
        usb_host_interface_release(client_, c->device_, c->info_.interface_number);
    if (err != ESP_OK) {
      log_close_failure(*c, "usb_host_interface_release", err);
      return false;
    }
    c->interface_claimed_ = false;
    // (no transfer is in flight -- checked above -- so these cannot fail)
    usb_host_transfer_free(c->in_transfer_);
    usb_host_transfer_free(c->out_transfer_);
    c->in_transfer_ = nullptr;
    c->out_transfer_ = nullptr;
  }
  const esp_err_t err = usb_host_device_close(client_, c->device_);
  // (ESP_ERR_NOT_FOUND: the library has no record of this client having it
  // open, so there is nothing left to close)
  if (err != ESP_OK && err != ESP_ERR_NOT_FOUND) {
    log_close_failure(*c, "usb_host_device_close", err);
    return false;
  }
  c->device_ = nullptr;
  logger_.debug("{} controller {:04x}:{:04x} released", name(c->info_.protocol), c->info_.vid,
                c->info_.pid);
  std::lock_guard<std::mutex> lk(mutex_);
  controllers_.erase(std::remove(controllers_.begin(), controllers_.end(), c), controllers_.end());
  return true;
}

void XboxHost::log_close_failure(Controller &c, const char *what, esp_err_t err) {
  // once per controller: the stopping task retries every 10 ms
  if (c.close_error_logged_)
    return;
  c.close_error_logged_ = true;
  logger_.warn("{} controller {:04x}:{:04x}: {} failed ({}); retrying", name(c.info_.protocol),
               c.info_.vid, c.info_.pid, what, esp_err_to_name(err));
}

std::shared_ptr<XboxHost::Controller> XboxHost::find(const Controller *c) const {
  std::lock_guard<std::mutex> lk(mutex_);
  auto it = std::find_if(controllers_.begin(), controllers_.end(),
                         [&](const auto &x) { return x.get() == c; });
  return it != controllers_.end() ? *it : nullptr;
}

void XboxHost::in_transfer_cb(usb_transfer_t *transfer) {
  auto *c = static_cast<Controller *>(transfer->context);
  c->host_.on_in_done(c, transfer);
}

void XboxHost::out_transfer_cb(usb_transfer_t *transfer) {
  auto *c = static_cast<Controller *>(transfer->context);
  c->host_.on_out_done(c, transfer);
}

void XboxHost::on_in_done(Controller *c, usb_transfer_t *transfer) {
  {
    std::lock_guard<std::mutex> lk(c->mutex_);
    c->in_busy_ = false;
  }
  if (transfer->status == USB_TRANSFER_STATUS_COMPLETED) {
    handle_packet(c, std::span<const uint8_t>(transfer->data_buffer, transfer->actual_num_bytes));
  } else if (transfer->status != USB_TRANSFER_STATUS_NO_DEVICE &&
             transfer->status != USB_TRANSFER_STATUS_CANCELED) {
    logger_.debug("{:04x}:{:04x}: input transfer status {}", c->info_.vid, c->info_.pid,
                  static_cast<int>(transfer->status));
  }
  // (a transfer back with "no device" precedes the device-gone event: do not
  // resubmit it, the endpoint is going away)
  const bool device_left = transfer->status == USB_TRANSFER_STATUS_NO_DEVICE ||
                           transfer->status == USB_TRANSFER_STATUS_CANCELED;
  // (a closing controller is not resubmitted: the task loop releases it once
  // this callback has returned, see task_fn())
  std::lock_guard<std::mutex> lk(c->mutex_);
  if (!c->closing_ && !device_left && !c->gone_.load() && !stopping_.load()) {
    transfer->num_bytes = c->ep_in_mps_;
    c->in_busy_ = usb_host_transfer_submit(transfer) == ESP_OK;
  }
}

void XboxHost::on_out_done(Controller *c, usb_transfer_t *transfer) {
  if (transfer->status != USB_TRANSFER_STATUS_COMPLETED &&
      transfer->status != USB_TRANSFER_STATUS_NO_DEVICE &&
      transfer->status != USB_TRANSFER_STATUS_CANCELED)
    logger_.debug("{:04x}:{:04x}: output transfer status {}", c->info_.vid, c->info_.pid,
                  static_cast<int>(transfer->status));
  // (a closing controller sends nothing more: the task loop releases it once
  // this callback has returned, see task_fn())
  std::lock_guard<std::mutex> lk(c->mutex_);
  c->out_busy_ = false;
  if (!c->closing_ && !c->gone_.load())
    c->submit_next_output_locked();
}

void XboxHost::handle_packet(Controller *c, std::span<const uint8_t> data) {
  if (c->info_.protocol == Protocol::XInput) {
    if (auto in = xinput::parse_report(data))
      publish(c, xbox::to_gamepad_state(*in));
    return;
  }
  const auto header = gip::parse_header(data);
  if (!header)
    return;
  if (header->wants_ack()) {
    const auto ack = gip::acknowledge(*header);
    c->queue_output({ack.begin(), ack.end()}, false);
  }
  switch (static_cast<gip::Command>(header->command)) {
  case gip::Command::Input:
    if (auto in = gip::parse_input(data, c->has_share_)) {
      bool guide = false;
      {
        std::lock_guard<std::mutex> lk(c->mutex_);
        guide = c->guide_;
      }
      publish(c, xbox::to_gamepad_state(*in, guide));
    }
    break;
  case gip::Command::VirtualKey:
    if (auto down = gip::parse_guide(data)) {
      GamepadState s;
      {
        std::lock_guard<std::mutex> lk(c->mutex_);
        c->guide_ = *down;
        s = c->state_;
      }
      s.set(GamepadState::Button::Home, *down);
      publish(c, s);
    }
    break;
  case gip::Command::Announce: {
    // (re)announced: power it on (again)
    uint8_t seq = 0;
    {
      std::lock_guard<std::mutex> lk(c->mutex_);
      seq = c->sequence_.next();
    }
    const auto on = gip::power_on(seq);
    c->queue_output({on.begin(), on.end()}, false);
    break;
  }
  default:
    break; // status, identify, ... : nothing to do
  }
}

void XboxHost::publish(Controller *c, const GamepadState &state) {
  bool changed = false;
  {
    std::lock_guard<std::mutex> lk(c->mutex_);
    changed = !same_state(c->state_, state);
    c->state_ = state;
  }
  if (!config_.on_state || (config_.only_on_change && !changed))
    return;
  if (auto sp = find(c))
    config_.on_state(sp, state);
}
