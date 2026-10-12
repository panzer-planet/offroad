#pragma once

#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

// The smallest JSON reader that does nested tables: objects, arrays, strings, numbers, bools.
// Lookups of missing keys return a null value, so callers chain them with defaults.
// ponytail: no string escapes, no error positions; the files are ours.
struct Json
{
	enum Type { kNull, kBool, kNumber, kString, kArray, kObject } type = kNull;
	std::string key;    // member name when inside an object
	std::string string; // kString
	double number = 0.0; // kNumber, or 0 / 1 for kBool
	std::vector<Json> items; // array elements or object members

	const Json& operator[](const char* name) const
	{
		if (type == kObject)
			for (const Json& item : items)
				if (item.key == name)
					return item;
		return none();
	}
	const Json& operator[](size_t i) const { return type == kArray && i < items.size() ? items[i] : none(); }
	const Json& operator[](int i) const { return (*this)[size_t(i)]; }
	float num(float fallback = 0.0f) const { return type == kNumber || type == kBool ? float(number) : fallback; }
	const char* str(const char* fallback = "") const { return type == kString ? string.c_str() : fallback; }
	bool is(const char* text) const { return type == kString && string == text; }
	// True if a string array holds text (or the value itself is that string).
	bool contains(const char* text) const
	{
		if (is(text))
			return true;
		for (const Json& item : items)
			if (item.is(text))
				return true;
		return false;
	}
	static const Json& none()
	{
		static const Json kNone;
		return kNone;
	}

	// A null value if the text is not JSON.
	static Json parse(const std::string& text)
	{
		const char* p = text.c_str();
		Json value;
		return parseValue(p, value) ? value : Json();
	}

private:
	static void skip(const char*& p)
	{
		while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')
			++p;
	}

	static bool parseString(const char*& p, std::string& out)
	{
		if (*p != '"')
			return false;
		const char* start = ++p;
		while (*p && *p != '"')
			++p;
		if (!*p)
			return false;
		out.assign(start, p);
		++p;
		return true;
	}

	static bool parseValue(const char*& p, Json& out)
	{
		skip(p);
		if (*p == '{' || *p == '[') {
			const bool object = *p == '{';
			const char close = object ? '}' : ']';
			out.type = object ? kObject : kArray;
			++p;
			skip(p);
			if (*p == close)
				return ++p, true;
			for (;;) {
				Json item;
				skip(p);
				if (object) {
					if (!parseString(p, item.key))
						return false;
					skip(p);
					if (*p++ != ':')
						return false;
				}
				if (!parseValue(p, item))
					return false;
				out.items.push_back(std::move(item));
				skip(p);
				if (*p == ',') {
					++p;
					continue;
				}
				if (*p == close)
					return ++p, true;
				return false;
			}
		}
		if (*p == '"') {
			out.type = kString;
			return parseString(p, out.string);
		}
		if (std::strncmp(p, "true", 4) == 0 || std::strncmp(p, "false", 5) == 0) {
			out.type = kBool;
			out.number = *p == 't' ? 1.0 : 0.0;
			p += *p == 't' ? 4 : 5;
			return true;
		}
		if (std::strncmp(p, "null", 4) == 0) {
			p += 4;
			return true;
		}
		char* end;
		out.number = std::strtod(p, &end);
		if (end == p)
			return false;
		out.type = kNumber;
		p = end;
		return true;
	}
};
