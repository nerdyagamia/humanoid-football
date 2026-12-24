#pragma once
struct MDNSClass { bool begin(const char *) { return true; } };
inline MDNSClass MDNS;
