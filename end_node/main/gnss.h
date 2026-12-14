#pragma once
#include <stdbool.h>

// Parses an RMC sentence in place. Only valid fixes with matching checksums pass.
bool parse_rmc(char *line, float *lat, float *lon);
