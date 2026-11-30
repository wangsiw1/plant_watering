#pragma once

#include <functional>

// Optional policy for a synchronous send. The sender borrows the guard until
// the call returns. Every transmission attempt, including retries, uses it.
class BtTransmitGuard {
 public:
  virtual bool current() const = 0;
  virtual bool tryStart(const std::function<bool()>& startRadio) const = 0;

 protected:
  ~BtTransmitGuard() = default;
};
