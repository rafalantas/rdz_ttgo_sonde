/*
 * PilotCore.h
 * Pilotsonde (Meteomodem) frame handling without any hardware dependency:
 * bit stream parser (async 8N1 UART framing), CRC and field decoding.
 * Kept free of Arduino includes so it can be tested on a PC.
 *
 * Frame (50 bytes, 4800 baud, every byte sent as start(0) + 8 data bits LSB first + stop(1)):
 *    0..3   AA AA AA 01 header
 *    4      number of satellites
 *    5      fix (3 = 3D fix; 1 = no fix, position and date are placeholders)
 *    6..9   latitude   int32 BE, 1e-6 deg
 *   10..13  longitude  int32 BE, 1e-6 deg
 *   14..17  altitude   int32 BE, 1e-2 m
 *   18..23  vE, vN, vU int16 BE each, 1e-2 m/s
 *   24..27  UTC time   uint32 BE, hhmmssmmm
 *   28..31  UTC date   uint32 BE, ddmmyy
 *   32..47  DOP and per satellite values (not used here)
 *   48..49  CRC16 BE (reflected poly 0xA001, init 0xFFFF) over bytes 0..47
 * The sonde sends no serial number.
 *
 * SPDX-License-Identifier:	GPL-2.0+
 */
#ifndef PILOTCORE_H
#define PILOTCORE_H

#include <stdint.h>
#include <string.h>

#define PILOT_FRAMELEN 50
#define PILOT_HEADERLEN 4

// One byte as it is on the air: start 0, 8 data bits LSB first, stop 1.
#define PILOT_SYM_PREAMBLE 0x0AB   // 0010101011 = 0xAA
#define PILOT_SYM_HEADER   0x101   // 0100000001 = 0x01
// 30 bit pattern: two 0xAA symbols followed by the 0x01 symbol. Two repeats are required
// because the radio's sync word may already consume the first one.
#define PILOT_PATTERN ((uint32_t(PILOT_SYM_PREAMBLE)<<20) | (uint32_t(PILOT_SYM_PREAMBLE)<<10) | PILOT_SYM_HEADER)
#define PILOT_PATTERN_MASK 0x3FFFFFFFu

struct PilotData {
	int sats, fix;
	double lat, lon, alt;
	double ve, vn, vu;
	int hh, mm, ss, ms;
	int dd, mo, yy;   // yy: 4 digit year
};

#define PILOT_OK 0
#define PILOT_ERR_IMPLAUSIBLE -1
#define PILOT_ERR_NOFIX -2

static inline uint16_t pilotCrc(const uint8_t *d, int len)
{
	uint16_t rem = 0xFFFF;
	for(int i=0; i<len; i++) {
		rem ^= d[i];
		for(int j=0; j<8; j++) rem = (rem&1) ? (rem>>1) ^ 0xA001 : rem>>1;
	}
	return rem;
}

static inline bool pilotCheckCRC(const uint8_t *f)
{
	return pilotCrc(f, PILOT_FRAMELEN-2) == (uint16_t)((f[PILOT_FRAMELEN-2]<<8) | f[PILOT_FRAMELEN-1]);
}

static inline int32_t pilotI32(const uint8_t *p) { return (int32_t)(((uint32_t)p[0]<<24) | ((uint32_t)p[1]<<16) | ((uint32_t)p[2]<<8) | p[3]); }
static inline uint32_t pilotU32(const uint8_t *p) { return (uint32_t)pilotI32(p); }
static inline int16_t pilotI16(const uint8_t *p) { return (int16_t)((p[0]<<8) | p[1]); }

static inline bool pilotLeap(int y) { return (y%4==0 && y%100!=0) || y%400==0; }
static inline int pilotDaysInMonth(int y, int m) {
	static const uint8_t dm[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
	return (m==2 && pilotLeap(y)) ? 29 : dm[m-1];
}

/* Frame must have a valid CRC. Returns PILOT_OK, PILOT_ERR_NOFIX (no position yet) or
 * PILOT_ERR_IMPLAUSIBLE. */
static inline int pilotDecode(const uint8_t *f, PilotData &d)
{
	d.sats = f[4];
	d.fix = f[5];
	if(d.fix != 3) return PILOT_ERR_NOFIX;
	d.lat = pilotI32(f+6) * 1e-6;
	d.lon = pilotI32(f+10) * 1e-6;
	d.alt = pilotI32(f+14) * 1e-2;
	d.ve = pilotI16(f+18) * 1e-2;
	d.vn = pilotI16(f+20) * 1e-2;
	d.vu = pilotI16(f+22) * 1e-2;
	uint32_t t = pilotU32(f+24), dt = pilotU32(f+28);
	d.ms = t%1000; t /= 1000; d.ss = t%100; t /= 100; d.mm = t%100; d.hh = t/100;
	d.yy = 2000 + dt%100; dt /= 100; d.mo = dt%100; d.dd = dt/100;
	if(d.yy < 2020 || d.mo < 1 || d.mo > 12) return PILOT_ERR_IMPLAUSIBLE;
	if(d.dd < 1 || d.dd > pilotDaysInMonth(d.yy, d.mo)) return PILOT_ERR_IMPLAUSIBLE;
	if(d.hh > 23 || d.mm > 59 || d.ss > 60 || t > 235960) return PILOT_ERR_IMPLAUSIBLE;
	if(d.lat < -90 || d.lat > 90 || d.lon < -180 || d.lon > 180) return PILOT_ERR_IMPLAUSIBLE;
	if(d.lat == 0 && d.lon == 0) return PILOT_ERR_IMPLAUSIBLE;
	if(d.alt < -500 || d.alt > 60000) return PILOT_ERR_IMPLAUSIBLE;
	return PILOT_OK;
}

/* Seconds since 1970-01-01 UTC. */
static inline uint32_t pilotUnixTime(const PilotData &d)
{
	int days = 0;
	for(int y=1970; y<d.yy; y++) days += pilotLeap(y) ? 366 : 365;
	for(int m=1; m<d.mo; m++) days += pilotDaysInMonth(d.yy, m);
	days += d.dd - 1;
	return (uint32_t)days*86400u + d.hh*3600u + d.mm*60u + d.ss;
}

/* Bit stream parser. Bits are pushed in the order they are received. The polarity does not
 * matter: the pattern is searched in both polarities. Phase of the bit stream does not matter. */
class PilotBitParser {
public:
	uint8_t frame[PILOT_FRAMELEN];
	bool inverted;
	PilotBitParser() { reset(); }
	void reset() { shift = 0; collecting = false; inverted = false; nbits = 0; nbytes = 0; }
	bool isCollecting() const { return collecting; }
	/* Returns true when a complete frame (CRC not yet checked) is in frame[]. */
	bool pushBit(int bit)
	{
		if(!collecting) {
			shift = (shift<<1) | (bit&1);
			if((shift & PILOT_PATTERN_MASK) == PILOT_PATTERN) start(false);
			else if((~shift & PILOT_PATTERN_MASK) == PILOT_PATTERN) start(true);
			return false;
		}
		bit = (bit&1) ^ (inverted?1:0);
		sym = (sym<<1) | bit;
		if(++nbits < 10) return false;
		nbits = 0;
		// sym: bit9 = start (0), bit8..bit1 = data bits d0..d7 (first received is d0), bit0 = stop (1)
		if((sym & 0x200) || !(sym & 1)) { collecting = false; shift = 0; return false; }  // framing error
		uint8_t b = 0;
		for(int i=0; i<8; i++) if(sym & (1<<(8-i))) b |= 1<<i;
		frame[nbytes++] = b;
		if(nbytes >= PILOT_FRAMELEN) { collecting = false; shift = 0; return true; }
		return false;
	}
private:
	uint64_t shift;
	uint16_t sym;
	bool collecting;
	int nbits, nbytes;
	void start(bool inv)
	{
		inverted = inv; collecting = true; nbits = 0; sym = 0;
		frame[0] = frame[1] = frame[2] = 0xAA; frame[3] = 0x01; nbytes = PILOT_HEADERLEN;
	}
};

#endif
