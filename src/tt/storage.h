#pragma once
#include "tt/progress.h"
#include "base/config.h"
#include <iomanip>
#include <sstream>

namespace tt::tour::storage {
using std::string;
using gt3r::IniDocument;
using gt3r::FormatError;
template<class... T> string pack(const T&... fields) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out<<std::setprecision(9);
    ((out<<fields<<' '),...);
    auto text=out.str();
    if(!text.empty())text.pop_back();
    return text;
}
template<class... T> void unpack(const string& value,T&... fields) {
    std::istringstream in(value);
    in.imbue(std::locale::classic());
    if(!(in>>...>>fields))throw FormatError("Incomplete rider data");
    in>>std::ws;
    if(!in.eof())throw FormatError("Unexpected rider data");
}
string setup(const Tune& tune);
Tune setup(const string& text);
string style(const Form& form);
Form style(const string& text);
void outfit(IniDocument& d,const string& page,const Gear& gear);
Gear outfit(const IniDocument& d,const string& page,const Events& events);
void save_file(const string& path,gt3r::ByteSpan data);
string import_extension(const string& path);
string text_file(const string& path);
// Exclusive creation, byte-for-byte verification. False means it already exists.
bool create_file(const string& path,gt3r::ByteSpan bytes);
} // namespace tt::tour::storage
