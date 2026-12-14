#ifndef ROVER_NTRIP_H
#define ROVER_NTRIP_H

#include <Arduino.h>

struct RoverNtripStatus
{
    bool configured = false;
    bool connected = false;
    uint32_t correctionBytes = 0;
    String state;
    String host;
    uint16_t port = 2101;
    String mountpoint;
    bool usernameConfigured = false;
    bool passwordConfigured = false;
};

bool configureRoverNtrip(const String &host, uint16_t port, const String &username,
                         const String &password, const String &mountpoint);
void loopRoverNtrip();
RoverNtripStatus roverNtripStatus();

#endif
