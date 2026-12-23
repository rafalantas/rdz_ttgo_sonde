// Host test of RX_FSK/src/PilotCore.h:  g++ -O1 -I../RX_FSK/src pilot_core_test.cpp -o pilot_core_test && ./pilot_core_test pilot_frames.txt
#include <stdio.h>
#include <stdlib.h>
#include <vector>
#include <string>
#include "PilotCore.h"

static int fails = 0;
#define CHECK(c, ...) do { if(!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while(0)

typedef std::vector<int> Bits;
static void putByte(Bits &b, uint8_t v) { b.push_back(0); for(int i=0;i<8;i++) b.push_back((v>>i)&1); b.push_back(1); }
// frame as sent: optional extra preamble bytes in front, arbitrary leading noise bits
static Bits air(const uint8_t *f, int extraAA, int lead, bool inv, unsigned seed, int skipAA = 0)
{
	Bits b; srand(seed);
	for(int i=0;i<lead;i++) b.push_back(rand()&1);
	for(int i=0;i<extraAA;i++) putByte(b, 0xAA);
	for(int i=skipAA;i<PILOT_HEADERLEN;i++) putByte(b, f[i]);   // header bytes (AA AA AA 01), possibly without the first ones
	for(int i=PILOT_HEADERLEN;i<PILOT_FRAMELEN;i++) putByte(b, f[i]);
	for(int i=0;i<40;i++) b.push_back(rand()&1);
	if(inv) for(size_t i=0;i<b.size();i++) b[i] ^= 1;
	return b;
}
static int feed(PilotBitParser &p, const Bits &b, std::vector<std::vector<uint8_t> > &out)
{
	int n = 0;
	for(size_t i=0;i<b.size();i++) if(p.pushBit(b[i])) { out.push_back(std::vector<uint8_t>(p.frame, p.frame+PILOT_FRAMELEN)); n++; }
	return n;
}
static void fixcrc(uint8_t *f) { uint16_t c = pilotCrc(f, 48); f[48] = c>>8; f[49] = c&0xff; }

int main(int argc, char **argv)
{
	std::vector<std::vector<uint8_t> > frames;
	FILE *fp = fopen(argc>1 ? argv[1] : "pilot_frames.txt", "r");
	if(!fp) { printf("no frames file\n"); return 2; }
	char line[512];
	while(fgets(line, sizeof line, fp)) {
		std::vector<uint8_t> f; unsigned v; char *s = line; int n;
		while(sscanf(s, "%x%n", &v, &n) == 1) { f.push_back(v); s += n; }
		if(f.size() == PILOT_FRAMELEN) frames.push_back(f);
	}
	fclose(fp);
	printf("%zu frames loaded\n", frames.size());
	CHECK(frames.size() > 100, "too few frames");

	// 1. all real frames: CRC, decode, plausible. The file has frames without GPS fix too
	// (the sonde was indoors for a while). Two frames in the file were received with a bad CRC.: those must be rejected as "no fix".
	int ok = 0, nofix = 0, bad = 0, crcbad = 0, fix3 = 0;
	for(size_t i=0;i<frames.size();i++) {
		PilotData d;
		if(!pilotCheckCRC(&frames[i][0])) { crcbad++; continue; }
		if(frames[i][5] == 3) fix3++;
		int r = pilotDecode(&frames[i][0], d);
		if(r == PILOT_OK) ok++; else if(r == PILOT_ERR_NOFIX) nofix++; else { bad++; printf("implausible: frame %zu sats %d lat %.6f lon %.6f alt %.2f\n", i, d.sats, d.lat, d.lon, d.alt); }
	}
	printf("frames: %d ok, %d no fix, %d implausible, %d bad CRC\n", ok, nofix, bad, crcbad);
	CHECK(crcbad == 2 && bad == 0 && ok == fix3 && ok > 50, "decode counts");
	PilotData d; CHECK(pilotDecode(&frames[0][0], d) == PILOT_OK, "first frame");
	printf("first: %.6f %.6f alt %.2f  %02d:%02d:%02d.%03d %04d-%02d-%02d unix %u sats %d\n", d.lat, d.lon, d.alt, d.hh, d.mm, d.ss, d.ms, d.yy, d.mo, d.dd, pilotUnixTime(d), d.sats);
	CHECK(d.yy == 2026 && d.mo == 12 && d.dd == 23 && d.hh == 9 && d.mm == 23, "date/time of first frame");
	{ PilotData e = {}; e.yy=2026; e.mo=12; e.dd=23; e.hh=9; e.mm=23; e.ss=0; CHECK(pilotUnixTime(e) == 1798017780u, "unix time %u", pilotUnixTime(e)); }
	{ PilotData e = {}; e.yy=2000+0; e.mo=1; e.dd=1; CHECK(pilotUnixTime(e) == 946684800u, "unix 2000"); }

	// 2. bit stream parser, every polarity / noise lead-in / bit phase / preamble length
	int total = 0, good = 0;
	for(int inv=0; inv<2; inv++)
	for(int lead=0; lead<20; lead++)
	for(int extra=0; extra<4; extra++) {
		const std::vector<uint8_t> &f = frames[(lead*7+extra*3+inv) % frames.size()];
		PilotBitParser p; std::vector<std::vector<uint8_t> > out;
		Bits b = air(&f[0], extra, lead, inv, 1000+lead*13+extra, 0);
		feed(p, b, out); total++;
		if(out.size() == 1 && out[0] == f) good++;
		else CHECK(false, "inv %d lead %d extra %d -> %zu frames", inv, lead, extra, out.size());
		CHECK(out.empty() || p.inverted == (inv==1), "polarity flag");
	}
	printf("parser: %d/%d streams ok\n", good, total);

	// 3. hardware sync took the first AA (stream starts after it): still found; two consumed: not required
	{
		PilotBitParser p; std::vector<std::vector<uint8_t> > out;
		Bits b = air(&frames[5][0], 0, 0, false, 7, 1);
		feed(p, b, out);
		CHECK(out.size() == 1, "header without the first 0xAA: %zu", out.size());
	}
	// 4. two frames in a row with noise between them
	{
		PilotBitParser p; std::vector<std::vector<uint8_t> > out;
		Bits b = air(&frames[1][0], 1, 5, false, 11), c = air(&frames[2][0], 3, 977, true, 12);
		b.insert(b.end(), c.begin(), c.end());
		feed(p, b, out);
		CHECK(out.size() == 2 && out[0] == frames[1] && out[1] == frames[2], "two frames: %zu", out.size());
	}
	// 5. pure noise must not yield frames with valid CRC
	{
		PilotBitParser p; std::vector<std::vector<uint8_t> > out; srand(99); int valid = 0, hits = 0;
		for(int i=0;i<2000000;i++) if(p.pushBit(rand()&1)) { hits++; if(pilotCheckCRC(p.frame)) valid++; }
		printf("noise: %d false frames, %d with valid CRC\n", hits, valid);
		CHECK(valid == 0, "valid CRC in noise");
	}
	// 6. framing error (stop bit wrong) aborts, the next good frame is still found
	{
		Bits b = air(&frames[3][0], 1, 3, false, 21);
		b[3 + 10*12 + 9] ^= 1;    // corrupt a stop bit inside the frame
		Bits c = air(&frames[4][0], 1, 11, false, 22);
		b.insert(b.end(), c.begin(), c.end());
		PilotBitParser p; std::vector<std::vector<uint8_t> > out; feed(p, b, out);
		CHECK(out.size() == 1 && out[0] == frames[4], "after framing error: %zu", out.size());
	}
	// 7. rejects
	{
		uint8_t f[PILOT_FRAMELEN]; memcpy(f, &frames[0][0], PILOT_FRAMELEN); PilotData e;
		f[20] ^= 0x10; CHECK(!pilotCheckCRC(f), "bad CRC not detected");
		memcpy(f, &frames[0][0], PILOT_FRAMELEN); f[5] = 1; fixcrc(f);
		CHECK(pilotCheckCRC(f) && pilotDecode(f, e) == PILOT_ERR_NOFIX, "no fix");
		memcpy(f, &frames[0][0], PILOT_FRAMELEN); f[28]=0; f[29]=0; f[30]=0x0b; f[31]=0xee; fixcrc(f);   // bad date
		CHECK(pilotDecode(f, e) == PILOT_ERR_IMPLAUSIBLE, "date");
		memcpy(f, &frames[0][0], PILOT_FRAMELEN); f[6]=0x7f; fixcrc(f);   // latitude out of range
		CHECK(pilotDecode(f, e) == PILOT_ERR_IMPLAUSIBLE, "lat");
		memcpy(f, &frames[0][0], PILOT_FRAMELEN); f[24]=0x7f; fixcrc(f);   // time out of range
		CHECK(pilotDecode(f, e) == PILOT_ERR_IMPLAUSIBLE, "time");
		// the no-fix frame as the sonde sends it
		memcpy(f, &frames[0][0], PILOT_FRAMELEN); f[4]=0; f[5]=1; fixcrc(f);
		CHECK(pilotDecode(f, e) == PILOT_ERR_NOFIX, "no fix as sent");
	}
	printf(fails ? "%d FAILED\n" : "all tests passed\n", fails);
	return fails != 0;
}
