#include <contour/ipc/protocol.hpp>
#include <QtEndian>
#include <algorithm>
#include <stdexcept>

namespace contour::ipc {
Json session_identity(const Json &snapshot) {
  if (!snapshot.is_object())
    throw std::runtime_error("Invalid authoritative service session");
  const auto boot = snapshot.at("boot").get<std::string>();
  if (boot.empty() || boot.size() > 64)
    throw std::runtime_error("Invalid authoritative service boot");
  auto id = [&](const char *key) {
    const auto &value = snapshot.at(key);
    if (!value.is_number_unsigned())
      throw std::runtime_error("Authoritative service identities must be unsigned");
    return value.get<std::uint64_t>();
  };
  return {{"boot", boot},
          {"generation", id("generation")},
          {"operation", id("operation")},
          {"snapshot_revision", id("snapshot_revision")}};
}
QByteArray encode(const Envelope &e, bool priority) {
  Json j = {{"boot", e.boot},
            {"generation", e.generation},
            {"operation", e.operation},
            {"command", e.command},
            {"body", e.body}};
  auto payload = j.dump();
  const auto cap = priority ? PriorityLimit : NormalLimit;
  if (payload.size() + 16 > cap)
    throw std::runtime_error("IPC message exceeds channel limit");
  QByteArray out(16, 0);
  std::copy_n("CCN1", 4, out.data());
  qToLittleEndian<std::uint16_t>(1, out.data() + 4);
  qToLittleEndian<std::uint16_t>(0, out.data() + 6);
  qToLittleEndian<std::uint16_t>(std::uint16_t(e.kind), out.data() + 8);
  qToLittleEndian<std::uint32_t>(std::uint32_t(payload.size()), out.data() + 12);
  out.append(payload.data(), qsizetype(payload.size()));
  return out;
}
std::vector<Envelope> Decoder::append(const QByteArray &bytes) {
  auto cap = priority_ ? PriorityLimit : NormalLimit;
  if (bytes.size() + pending_.size() > 8 * cap)
    throw std::runtime_error("IPC receive burst exceeds bound");
  pending_ += bytes;
  std::vector<Envelope> out;
  while (pending_.size() >= 16) {
    const char *p = pending_.data();
    if (pending_.first(4) != "CCN1" || qFromLittleEndian<std::uint16_t>(p + 4) != 1 ||
        qFromLittleEndian<std::uint16_t>(p + 6) != 0 ||
        qFromLittleEndian<std::uint16_t>(p + 10) != 0)
      throw std::runtime_error("IPC protocol version/header mismatch");
    auto kind = qFromLittleEndian<std::uint16_t>(p + 8);
    auto size = qFromLittleEndian<std::uint32_t>(p + 12);
    if (kind < 1 || kind > 6 || size > cap - 16)
      throw std::runtime_error("Invalid IPC type or length");
    if (pending_.size() < 16 + size)
      break;
    auto j = Json::parse(std::string(p + 16, p + 16 + size));
    if (!j.is_object() || j.size() != 5 || !j.at("body").is_object())
      throw std::runtime_error("Invalid IPC envelope");
    Envelope e;
    e.kind = Kind(kind);
    e.boot = j.at("boot").get<std::string>();
    if (e.boot.size() > 64)
      throw std::runtime_error("Invalid IPC boot identity");
    auto id = [&](const char *k) {
      if (!j.at(k).is_number_unsigned())
        throw std::runtime_error("IPC identities must be unsigned");
      return j.at(k).get<std::uint64_t>();
    };
    e.generation = id("generation");
    e.operation = id("operation");
    e.command = id("command");
    e.body = j.at("body");
    out.push_back(std::move(e));
    pending_.remove(0, 16 + size);
  }
  return out;
}
bool Mailbox::push(Envelope e) {
  std::lock_guard l(mutex_);
  auto action = e.body.value("action", std::string{});
  if (action == "stop" || action == "shutdown") {
    if (stop_)
      return false;
    stop_ = std::move(e);
    return true;
  }
  if (action == "jog_release") {
    if (release_)
      return false;
    release_ = std::move(e);
    return true;
  }
  if (action == "spindle_off") {
    if (spindle_off_)
      return false;
    spindle_off_ = std::move(e);
    return true;
  }
  if (action == "activate") {
    if (activation_)
      return false;
    activation_ = std::move(e);
    return true;
  }
  if (action == "feed") {
    feed_ = std::move(e);
    return true;
  }
  if (action == "jog_intent") {
    jog_ = std::move(e);
    return true;
  }
  if (action == "pause" || action == "resume") {
    if (transitions_.size() >= 16)
      return false;
    transitions_.push_back(std::move(e));
    return true;
  }
  if (ordinary_.size() >= 128)
    return false;
  ordinary_.push_back(std::move(e));
  return true;
}
std::optional<Envelope> Mailbox::control() {
  std::lock_guard l(mutex_);
  for (auto *slot : {&stop_, &release_, &spindle_off_, &activation_, &jog_, &feed_})
    if (*slot) {
      auto e = std::move(**slot);
      slot->reset();
      return e;
    }
  if (!transitions_.empty()) {
    auto e = std::move(transitions_.front());
    transitions_.pop_front();
    return e;
  }
  return {};
}
std::optional<Envelope> Mailbox::pop() {
  std::lock_guard l(mutex_);
  if (ordinary_.empty())
    return {};
  auto e = std::move(ordinary_.front());
  ordinary_.pop_front();
  return e;
}
bool Mailbox::stop_pending(std::string_view boot, std::uint64_t generation,
                           std::uint64_t operation) const {
  std::lock_guard lock(mutex_);
  return stop_ && stop_->boot == boot && stop_->generation == generation &&
         stop_->operation == operation;
}
void Mailbox::clear() {
  std::lock_guard l(mutex_);
  ordinary_.clear();
  transitions_.clear();
  stop_.reset();
  release_.reset();
  spindle_off_.reset();
  activation_.reset();
  jog_.reset();
  feed_.reset();
}
std::size_t Mailbox::size() const {
  std::lock_guard l(mutex_);
  return ordinary_.size() + transitions_.size() + bool(stop_) + bool(release_) +
         bool(spindle_off_) + bool(activation_) + bool(jog_) + bool(feed_);
}
} // namespace contour::ipc
