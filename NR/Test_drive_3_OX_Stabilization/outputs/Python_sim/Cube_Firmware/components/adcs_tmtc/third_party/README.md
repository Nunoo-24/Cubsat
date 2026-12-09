# Runtime JSON dependency

`nlohmann/json` **3.12.0**, MIT license. Unmodified single-header release:

- [json.hpp](https://raw.githubusercontent.com/nlohmann/json/v3.12.0/single_include/nlohmann/json.hpp)
- [license](https://raw.githubusercontent.com/nlohmann/json/v3.12.0/LICENSE.MIT)
- SHA256 of `nlohmann/json.hpp`:
  `aaf127c04cb31c406e5b04a63f1ae89369fccde6d8fa7cdda1ed4f32dfc5de63`

This is source required by the firmware at build time. It is vendored so clones
can build offline without a package manager or a globally installed JSON library.
Downloaded validation tools and temporary download copies stay in `chat_outputs`.
Only `adcs_tmtc` includes it privately; `adcs_core` has no JSON dependency.

The build disables library exceptions and implicit conversions. Input uses the
library SAX API, checks its return value and never requests a throwing DOM parse.
The output DOM has a fixed, shallow schema and validated finite values. Upgrades
require repeating the malformed-input, integer, UTF-8 and interoperability checks.
