// What the motor driver reports back. Drivers with no feedback are always ok.
#pragma once
#include <stdio.h>
#include "vesc.h"

struct DriverStatus {
  struct Side {
    bool answering = false;
    int fault = 0;
    bool ok() const { return answering && fault == 0; }
  };
  const char* type = "";
  bool hasFeedback = false;
  Side left, right;

  bool ok() const { return !hasFeedback || (left.ok() && right.ok()); }

  // Describes the problem for the user; empty if there is none.
  void describe(char* out, size_t size) const {
    out[0] = 0;
    if (ok()) return;
    if (!left.answering && !right.answering) {
      snprintf(out, size, "Motor driver not answering");
      return;
    }
    const bool l = !left.ok();
    const Side& s = l ? left : right;
    const char* name = l ? "Left" : "Right";
    if (!s.answering) snprintf(out, size, "%s motor driver not answering", name);
    else if (vesc::faultName(s.fault)) snprintf(out, size, "%s motor driver fault: %s", name, vesc::faultName(s.fault));
    else snprintf(out, size, "%s motor driver fault: code %d", name, s.fault);
  }
};
