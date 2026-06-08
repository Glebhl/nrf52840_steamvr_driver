#pragma once

#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// Tiny self-contained JSON implementation (parse + serialize). It deliberately
// keeps no external dependency so the driver still builds from just the OpenVR
// header. Objects preserve key insertion order so generated files read nicely.
namespace json {

enum class Type { Null, Bool, Number, String, Array, Object };

class Value {
  public:
    using Member = std::pair<std::string, Value>;

    Value() = default;
    Value(bool b) : m_type(Type::Bool), m_bool(b) {}
    Value(double n) : m_type(Type::Number), m_number(n) {}
    Value(int n) : m_type(Type::Number), m_number(static_cast<double>(n)) {}
    Value(unsigned int n) : m_type(Type::Number), m_number(static_cast<double>(n)) {}
    Value(long long n) : m_type(Type::Number), m_number(static_cast<double>(n)) {}
    Value(const char *s) : m_type(Type::String), m_string(s) {}
    Value(std::string s) : m_type(Type::String), m_string(std::move(s)) {}

    static Value Object() {
        Value v;
        v.m_type = Type::Object;
        return v;
    }
    static Value Array() {
        Value v;
        v.m_type = Type::Array;
        return v;
    }

    Type GetType() const { return m_type; }
    bool IsNull() const { return m_type == Type::Null; }
    bool IsObject() const { return m_type == Type::Object; }
    bool IsArray() const { return m_type == Type::Array; }
    bool IsString() const { return m_type == Type::String; }
    bool IsNumber() const { return m_type == Type::Number; }
    bool IsBool() const { return m_type == Type::Bool; }

    // Typed accessors with a fallback for missing / wrong-typed values, so
    // reading a config never throws on a malformed or partial file.
    std::string AsString(std::string fallback = {}) const {
        return m_type == Type::String ? m_string : std::move(fallback);
    }
    double AsNumber(double fallback = 0.0) const {
        return m_type == Type::Number ? m_number : fallback;
    }
    bool AsBool(bool fallback = false) const {
        return m_type == Type::Bool ? m_bool : fallback;
    }

    // Array / object size; 0 for scalars.
    std::size_t Size() const {
        if (m_type == Type::Array) return m_array.size();
        if (m_type == Type::Object) return m_object.size();
        return 0;
    }

    // Object member lookup. Returns a shared null Value when this is not an
    // object or the key is absent, so chains like root["a"]["b"] stay safe.
    const Value &operator[](std::string_view key) const;

    // Array element lookup. Returns a shared null Value when out of range.
    const Value &operator[](std::size_t index) const;

    bool Contains(std::string_view key) const;

    // Object iteration (members in insertion order).
    const std::vector<Member> &Members() const { return m_object; }

    // Builders (only meaningful on Object / Array values).
    Value &Set(std::string key, Value value);
    Value &Push(Value value);

    // Serializes to a string. `indent` > 0 pretty-prints with that many spaces.
    std::string Dump(int indent = 2) const;

  private:
    void DumpTo(std::string &out, int indent, int depth) const;

    Type m_type = Type::Null;
    bool m_bool = false;
    double m_number = 0.0;
    std::string m_string;
    std::vector<Value> m_array;
    std::vector<Member> m_object;
};

// Parses `text` as JSON. On success returns true and fills `out`; on failure
// returns false and, if provided, writes a human-readable reason to `error`.
bool Parse(std::string_view text, Value &out, std::string *error = nullptr);

} // namespace json
