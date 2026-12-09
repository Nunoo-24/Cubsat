#pragma once

// HOST-ONLY: binary PGM (P5, 8-bit) read/write, so recorded or synthetic Gray8
// frames can be stored, inspected with any image viewer and replayed through
// the portable detector. Not part of adcs_core.

#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

namespace sensing_support {

struct GrayImage {
    std::uint16_t width = 0;
    std::uint16_t height = 0;
    std::vector<std::uint8_t> pixels;  // row-major, stride = width
};

inline bool write_pgm(const std::string& path, const GrayImage& img) {
    if (img.pixels.size() != static_cast<std::size_t>(img.width) * img.height) {
        return false;
    }
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        return false;
    }
    out << "P5\n" << img.width << ' ' << img.height << "\n255\n";
    out.write(reinterpret_cast<const char*>(img.pixels.data()), static_cast<std::streamsize>(img.pixels.size()));
    return static_cast<bool>(out);
}

namespace pgm_detail {

// Reads the next header token, skipping whitespace and '#' comments.
inline bool next_token(std::istream& in, std::string& token) {
    token.clear();
    int c = in.get();
    while (c != EOF) {
        if (c == '#') {
            while (c != EOF && c != '\n') {
                c = in.get();
            }
        } else if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            c = in.get();
        } else {
            break;
        }
    }
    while (c != EOF && !(c == ' ' || c == '\t' || c == '\r' || c == '\n')) {
        token.push_back(static_cast<char>(c));
        c = in.get();
    }
    return !token.empty();
}

inline bool to_int(const std::string& s, long& out) {
    if (s.empty() || s.size() > 6) {
        return false;
    }
    out = 0;
    for (const char ch : s) {
        if (ch < '0' || ch > '9') {
            return false;
        }
        out = out * 10 + (ch - '0');
    }
    return true;
}

}  // namespace pgm_detail

// Accepts only binary P5 with maxval 255 and sizes 2..1600 x 2..1200.
inline bool read_pgm(const std::string& path, GrayImage& img, std::string& error) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        error = "cannot open " + path;
        return false;
    }
    std::string magic;
    std::string sw;
    std::string sh;
    std::string sm;
    long w = 0;
    long h = 0;
    long maxval = 0;
    if (!pgm_detail::next_token(in, magic) || magic != "P5") {
        error = "not a binary PGM (P5)";
        return false;
    }
    if (!pgm_detail::next_token(in, sw) || !pgm_detail::next_token(in, sh) || !pgm_detail::next_token(in, sm) ||
        !pgm_detail::to_int(sw, w) || !pgm_detail::to_int(sh, h) || !pgm_detail::to_int(sm, maxval)) {
        error = "bad PGM header";
        return false;
    }
    if (maxval != 255 || w < 2 || h < 2 || w > 1600 || h > 1200) {
        error = "unsupported PGM (maxval must be 255, size 2..1600 x 2..1200)";
        return false;
    }
    img.width = static_cast<std::uint16_t>(w);
    img.height = static_cast<std::uint16_t>(h);
    img.pixels.assign(static_cast<std::size_t>(w) * static_cast<std::size_t>(h), 0);
    in.read(reinterpret_cast<char*>(img.pixels.data()), static_cast<std::streamsize>(img.pixels.size()));
    if (in.gcount() != static_cast<std::streamsize>(img.pixels.size())) {
        error = "truncated PGM data";
        return false;
    }
    return true;
}

}  // namespace sensing_support
