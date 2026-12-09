# MCP251XFD runtime driver

MIT-licensed driver by Fabien MAILLY (Emandhal), pinned to commit
`be3e34c0db3f8ec71e0201cda8edb1e2bbe7a6c4` (version 1.0.10).
Upstream: https://github.com/Emandhal/MCP251XFD/tree/be3e34c0db3f8ec71e0201cda8edb1e2bbe7a6c4

MCP251XFD.h, ErrorsDef.h and LICENSE.md are copied unchanged.
Local patch in MCP251XFD.c: initialize NTSEG1/2 and DTSEG1/2 to their minimum
values before the sample-point loops. The loops always execute for the current
three tiers; explicit initialization avoids GCC 15's maybe-uninitialized error
without disabling diagnostics or changing selected timings. Host tests check
the resulting 1/5 Mbit/s timings at 20 and 40 MHz.
Conf_MCP251XFD.h is an unchanged copy of Conf_MCP251XFD_Template.h from that
commit. CHECK_NULL_PARAM is enabled by the build. The upstream source supports
compilation as C++; both host and ESP-IDF compile it as C++17. Its register
layout extensions are confined to this component, outside adcs_core.

These are required runtime sources, not downloaded build tools. Temporary
downloads/logs stay in chat_outputs. Vendored byte content is preserved by Git
attributes. Upgrades require host tests and explicit motor-component cross-build.
