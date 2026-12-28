#pragma once

#include <emscripten.h>

#include <array>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace motor::browser {
EM_JS(int, reference, (int parent, int kind, const char* key, double value), {
  return globalThis["raisimMotor"]["reference"](parent, kind, key ? UTF8ToString(key) : "", value);
});
EM_JS(void, release, (int id), {
  globalThis["raisimMotor"]["release"](id);
});
EM_JS(int, invoke, (int id, int size, const int* args), {
  return globalThis["raisimMotor"]["invoke"](id, ...HEAP32.subarray(args >> 2, (args >> 2) + size));
});
EM_JS(double, scalar, (int id, int op, int other), {
  return globalThis["raisimMotor"]["scalar"](id, op, other);
});
EM_JS(char*, stringValue, (int id), {
  const s = globalThis["raisimMotor"]["string"](id);
  const size = lengthBytesUTF8(s) + 1;
  const p = _malloc(size);
  stringToUTF8(s, p, size);
  return p;
});
EM_JS(unsigned, copyBuffer, (int id, float* dest, unsigned capacity, unsigned* columns), {
  const obj = globalThis["raisimMotor"]["array"](id);
  try {
    const view = obj["getBuffer"]("f32");
    try {
      const data = view["data"];
      const shape = view["shape"];
      if (shape.length !== 2 || !shape[1] || shape[0] * shape[1] !== data.length ||
          !view["c_contiguous"])
        throw new Error("Expected a contiguous two-dimensional motor buffer");
      HEAPU32[columns >>> 2] = shape[1];
      if (data.length && data.length <= capacity) HEAPF32.set(data, dest >>> 2);
      return data.length;
    } finally { view["release"](); }
  } finally { obj["destroy"](); }
});
EM_JS(void, chooseFile, (int folder), {
  globalThis["raisimMotor"]["open"](!!folder);
});
EM_JS(void, screenshot, (const char* name), {
  globalThis["raisimMotor"]["screenshot"](UTF8ToString(name));
});

struct Reference {
  int id;
  explicit Reference(int value) : id(value) {}
  ~Reference() { release(id); }
};

class object {
 public:
  object() = default;
  static object take(int id) {
    object o;
    o.ref_ = std::make_shared<Reference>(id);
    return o;
  }
  int id() const { return ref_->id; }
  object(const object&) = default;
  object& operator=(const object&) & = default;
  object(int n) : object(take(reference(0, 0, nullptr, n))) {}
  object(size_t n) : object(int(n)) {}
  object(double n) : object(take(reference(0, 1, nullptr, n))) {}
  object(bool b) : object(take(reference(0, 2, nullptr, b))) {}
  object(const char* s) : object(take(reference(0, 3, s, 0))) {}
  object(const std::string& s) : object(s.c_str()) {}

  void operator=(const object& v) && { scalar(id(), 0, v.id()); }
  object operator[](int n) const { return take(reference(id(), 4, nullptr, n)); }
  object operator[](size_t n) const { return (*this)[int(n)]; }
  object operator[](const char* s) const { return take(reference(id(), 5, s, 0)); }
  object operator[](const std::string& s) const { return (*this)[s.c_str()]; }
  object attr(const char* s) const { return take(reference(id(), 6, s, 0)); }
  bool contains(const char* s) const { return scalar(id(), 1, object(s).id()); }
  bool is_none() const { return scalar(id(), 2, 0); }
  size_t size() const { return scalar(id(), 3, 0); }
  bool is(const object& b) const { return scalar(id(), 4, b.id()); }
  template<class... Args>
  object operator()(const Args&... args) const {
    const std::array<object, sizeof...(Args)> values{object(args)...};
    std::array<int, sizeof...(Args)> ids{};
    for (size_t i = 0; i < ids.size(); ++i) ids[i] = values[i].id();
    return take(invoke(id(), ids.size(), ids.data()));
  }
  void append(const object& v) { attr("append")(v); }
  struct Iterator {
    const object* sequence;
    int index;
    object operator*() const { return (*sequence)[index]; }
    Iterator& operator++() { ++index; return *this; }
    bool operator!=(Iterator b) const { return index != b.index; }
  };
  Iterator begin() const { return {this, 0}; }
  Iterator end() const { return {this, int(size())}; }

 private:
  std::shared_ptr<Reference> ref_;
};

using handle = object;
using list = object;
using tuple = object;
using dict = object;
using str = std::string;
using int_ = int;
inline size_t len(const object& v) { return v.size(); }
template<class T>
bool isinstance(const object& v) {
  static_assert(std::is_same_v<T, int>);
  return scalar(v.id(), 5, 0);
}

struct Array {
  void assign(const object& source) {
    unsigned width = 0;
    const size_t n = copyBuffer(source.id(), values.data(), values.size(), &width);
    if (!width || n % width || n > values.max_size())
      throw std::runtime_error("Invalid motor buffer dimensions");
    if (n > values.size()) {
      values.resize(n);
      unsigned copiedWidth = 0;
      if (copyBuffer(source.id(), values.data(), n, &copiedWidth) != n || copiedWidth != width)
        throw std::runtime_error("Motor buffer changed during transfer");
    } else {
      values.resize(n);
    }
    columns = width;
  }
  size_t shape(int i) const { return i ? columns : values.size() / columns; }
  const float* data() const { return values.data(); }
  float operator()(size_t i, size_t j) const { return values[i * columns + j]; }
  size_t columns = 1;
  std::vector<float> values;
};

template<class T>
T cast(const object& o) {
  if constexpr (std::is_same_v<T, object>) {
    return o;
  } else if constexpr (std::is_same_v<T, std::string>) {
    char* ptr = stringValue(o.id());
    std::string s(ptr);
    std::free(ptr);
    return s;
  } else if constexpr (std::is_arithmetic_v<T>) {
    return T(scalar(o.id(), 6, 0));
  } else if constexpr (std::is_same_v<T, Array>) {
    Array a;
    a.assign(o);
    return a;
  } else {
    T v;
    v.reserve(o.size());
    for (const auto& e : o) v.push_back(cast<typename T::value_type>(e));
    return v;
  }
}
inline object cast(const std::vector<double>& v) {
  auto items = object::take(reference(0, 7, nullptr, 0));
  for (double value : v) items.append(value);
  return items;
}
inline object make_tuple(const std::string& key, const std::vector<double>& values) {
  auto pair = cast(std::vector<double>{});
  pair.append(key);
  pair.append(cast(values));
  return pair;
}
inline auto dictionaryItems(const object& d) {
  std::vector<std::pair<object, object>> entries;
  for (const auto& pair : object::take(reference(d.id(), 8, nullptr, 0)))
    entries.emplace_back(pair[0], pair[1]);
  return entries;
}
}  // namespace motor::browser
