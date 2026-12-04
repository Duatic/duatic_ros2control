/*
 * Copyright 2026 Duatic AG
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 * disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 * following disclaimer in the documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 * products derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace duatic::duadrive_interface::collision_pairs
{

/// No pair
inline constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();

/**
 * @brief The pair with the smallest distance
 * @param distances Per pair its distance [m], infinity when it is beyond the influence
 * @return Its index, kNone when no distance is finite
 */
inline std::size_t closest(const std::vector<double>& distances)
{
  std::size_t closest_pair = kNone;
  double closest_distance = std::numeric_limits<double>::infinity();
  for (std::size_t p = 0; p < distances.size(); p++) {
    if (distances[p] < closest_distance) {
      closest_pair = p;
      closest_distance = distances[p];
    }
  }
  return closest_pair;
}

/// The outcome of one cycle of a release
struct ReleaseCheck
{
  bool rearm{ true };         ///< No pair is within the release distance any more
  std::size_t trip{ kNone };  ///< The pair that freezes the system again, kNone if none does
};

/**
 * @brief One cycle of a release: a pair with a retrip limit freezes below it, and the limit follows outward motion;
 * a pair without one (infinity) freezes below the safety distance
 * @param distances Per pair its distance [m], infinity beyond the release distance
 * @param retrip_limits Per pair its retrip limit [m], updated in place
 * @param safety_margin The safety distance d_s [m]
 * @param tolerance How far below its largest distance since the release a pair may get [m]
 * @return Whether to re-arm, and the pair that trips: of several, the one farthest below its limit
 */
inline ReleaseCheck release_step(const std::vector<double>& distances, std::vector<double>& retrip_limits,
                                 double safety_margin, double tolerance)
{
  ReleaseCheck check;
  double deepest = 0.0;
  for (std::size_t p = 0; p < distances.size(); p++) {
    const double distance = distances[p];
    if (!std::isfinite(distance)) {
      retrip_limits[p] = std::numeric_limits<double>::infinity();
      continue;
    }
    check.rearm = false;
    const double limit = std::isinf(retrip_limits[p]) ? safety_margin : retrip_limits[p];
    if (distance < limit) {
      if (limit - distance > deepest) {
        deepest = limit - distance;
        check.trip = p;
      }
    } else if (!std::isinf(retrip_limits[p])) {
      retrip_limits[p] = std::max(retrip_limits[p], distance - tolerance);
    }
  }
  return check;
}

}  // namespace duatic::duadrive_interface::collision_pairs
