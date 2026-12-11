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

#include <span>

#include <algorithm>
#include <any>
#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>

namespace duatic::hardware_interface_plugins
{

namespace detail
{
template <class T>
struct is_span : std::false_type
{
};
template <class Element, std::size_t extent>
struct is_span<std::span<Element, extent>> : std::true_type
{
};
}  // namespace detail

// Data a plugin may get: no strings, containers or smart pointers, so it cannot resize or free the HWI's memory
// (a vector is offered as a span of its elements)
template <class T>
concept PlainData = std::is_trivially_copyable_v<T> && !std::is_pointer_v<T> && !detail::is_span<T>::value;

/**
 * Named views into the data of a hardware interface, which its plugins bind to once. Not synchronized: everything runs
 * in the real-time thread, and the storage behind a span must not be resized while the plugins exist (asserted by the
 * manager in debug builds). E.g.
 *   registry.add("serial_state", std::as_const(state_serial_kinematics_));            // hardware interface
 *   serial_state_ = registry.get<std::span<const SerialJointState>>("serial_state");  // plugin
 */
class DataRegistry
{
public:
  // A vector is offered as std::span<E> (std::span<const E> if const), anything else as Value* (const Value*)
  template <PlainData Element>
  void add(const std::string& name, std::vector<Element>& storage)
  {
    add_checked(name, std::span<Element>(storage), storage);
  }
  template <PlainData Element>
  void add(const std::string& name, const std::vector<Element>& storage)
  {
    add_checked(name, std::span<const Element>(storage), storage);
  }
  template <PlainData Value>
  void add(const std::string& name, Value& value)
  {
    entries_[name] = Entry{ std::any(&value), {} };
  }

  // nullopt if there is no entry of this name and exactly this type (including constness)
  template <class View>
  std::optional<View> get(const std::string& name) const
  {
    const auto entry = entries_.find(name);
    if (entry == entries_.end()) {
      return std::nullopt;
    }
    if (const View* view = std::any_cast<View>(&entry->second.view)) {
      return *view;
    }
    return std::nullopt;
  }

  // Whether the storage behind all spans is where it was when they were added
  bool unchanged() const
  {
    return std::all_of(entries_.begin(), entries_.end(),
                       [](const auto& entry) { return !entry.second.storage_check || entry.second.storage_check(); });
  }

private:
  struct Entry
  {
    std::any view;
    std::function<bool()> storage_check;  // empty for single values
  };

  template <class View, class Element>
  void add_checked(const std::string& name, View view, const std::vector<Element>& storage)
  {
    const Element* data = storage.data();
    const std::size_t size = storage.size();
    entries_[name] =
        Entry{ std::any(view), [&storage, data, size] { return storage.data() == data && storage.size() == size; } };
  }

  std::map<std::string, Entry> entries_;
};

}  // namespace duatic::hardware_interface_plugins
