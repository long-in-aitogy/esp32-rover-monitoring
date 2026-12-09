#ifndef NMEA_RECEIVER_H
#define NMEA_RECEIVER_H

#include "Top_Lvl_Config.h"
#include "WString.h"
#include <cstdint>
#include <array>

struct GnssTrafficCounters
{
	uint64_t bytesRead = 0;
	uint32_t nmeaSentences = 0;
};

// Counters only. Raw checksum-valid NMEA sentences are forwarded unchanged.
struct GnssTelemetrySnapshot
{
	bool hasData = false;
	uint32_t lastDataMs = 0;
	GnssTrafficCounters traffic;
	std::array<char, 96> lastGga = {};
	uint32_t lastGgaMs = 0;
};

void receiveNmeaFromGnss();
GnssTelemetrySnapshot getGnssTelemetrySnapshot();

#endif
