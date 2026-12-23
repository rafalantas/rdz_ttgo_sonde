/*
 * Pilot.h
 * Functions for decoding the Meteomodem Pilotsonde (V7/V9/V10b)
 * SPDX-License-Identifier:	GPL-2.0+
 */

#ifndef Pilot_h
#define Pilot_h

#include <stdlib.h>
#include <stdint.h>
#include <Arduino.h>
#ifndef inttypes_h
        #include <inttypes.h>
#endif
#include "DecoderBase.h"

class Pilot : public DecoderBase
{
private:
	void processPilotdata(uint8_t data);
public:
	Pilot();
	int setup(float frequency, int type = 0);
	int receive();
	int waitRXcomplete();
};

extern Pilot pilot;

#endif
