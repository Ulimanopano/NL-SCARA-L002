// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

namespace INA219 {
    // Takes a fresh, averaged current reading from the sensor with the given
    // name.  Returns false if the ina219 section, the sensor, or the bus is
    // missing, or the sensor does not respond.
    bool measure(const char* name, float& amps);
}
