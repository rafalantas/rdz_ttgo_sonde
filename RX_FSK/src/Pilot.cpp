/* Pilotsonde (Meteomodem) decoder. Frame format and parser: see PilotCore.h */

#include "Pilot.h"
#include "PilotCore.h"
#include "Radio.h"
#include "Sonde.h"

#define TAG "Pilot"
#include "logger.h"

/* The radio is used in continuous packet mode with a one byte hardware sync word that only
 * serves to start the FIFO. The sync word is the last 8 bit of a 0xAA preamble symbol
 * (0010101011 -> 10101011 = 0xAB). It is only needed for the first frame after tuning,
 * the software then searches the bit stream itself, in both polarities. If the hardware
 * never syncs (receiver polarity is the other way round), the sync word is inverted after
 * every timeout. */
static uint8_t syncByte[2] = { 0xAB, 0xAB };
static bool syncInverted = false;

/* The sonde's frequency is not known to better than a few kHz (the sonde drifts and
 * so does the radio's crystal), but the demodulator needs it within about the FSK
 * deviation (+/-2.2 kHz). Without a frame the receiver therefore steps through
 * offsets around the channel frequency, and through both polarities of the sync
 * word, and stays where a frame was decoded. */
#define OFS_STEP_HZ 1500
#define SEARCH_MS 650     // dwell per offset and polarity while searching (frames come every 500 ms)
/* Real sondes sit several kHz below their nominal frequency (found at -5..-7.5 kHz), so
 * the search starts there and works outwards. The position in this list is kept between
 * visits to the channel (the scanner leaves it after the no-reception timeout). */
static const int8_t ofsOrder[] = { -4, -5, -3, -6, -2, -1, 0, 1, 2, 3, 4, 5, 6 };
#define OFS_N (int)(sizeof(ofsOrder)/sizeof(ofsOrder[0]))
static int ofsIdx = 0;
static int ofsStep = ofsOrder[0];
static bool locked = false;
static uint8_t missCnt = 0;
static float baseFreq = 0;

static decoderSetupCfg pilotSetupCfg = {
	.bitrate = 4800,
	.rx_cfg = 0x00,
	.sync_cfg = 0x70,
	.sync_len = 1,
	.sync_data = syncByte,
	.preamble_cfg = 0x00 | 0x00 | 0x1F
};

static PilotBitParser parser;
static int haveNewFrame = 0;     // 0=none, 1=ok, 2=error (bad CRC, no fix, implausible)
static bool headerDetected = false;
static bool wasCollecting = false;
static uint32_t lastFrame = 0;   // time*2 + half second of the last frame handed out

Pilot::Pilot() {
}

int Pilot::setup(float frequency, int /*type*/)
{
	LOG_D(TAG, "Setup sx1278 for Pilotsonde\n");
	if(radio.ON()!=0) {
		LOG_W(TAG, "Setting SX1278 power on FAILED\n");
		return 1;
	}
	if(radio.setFSK()!=0) {
		LOG_W(TAG, "Setting FSK mode FAILED\n");
		return 1;
	}
	LOG_D(TAG, "Pilot: setting RX frequency to %f\n", frequency);
	baseFreq = frequency;
	int res = radio.setFrequency(frequency + (float)(ofsStep * OFS_STEP_HZ));

	syncByte[0] = syncInverted ? 0x54 : 0xAB;
	if(DecoderBase::setup(pilotSetupCfg, sonde.config.pilot.agcbw, sonde.config.pilot.rxbw)!=0) {
		return 1;
	}
	// Packet config 1: fixed len, no manchester, no crc, no address filter
	// Packet config 2: packet mode, msb(packetlen)=0
	if(radio.setPacketConfig(0x08, 0x40)!=0) {
		LOG_W(TAG, "Setting Packet config FAILED\n");
		return 1;
	}
	radio.setPayloadLength(0);  // infinite
	uint16_t afc = radio.getRawAFC();
	radio.startRX();
	delay(50);
	radio.setRawAFC(afc);
	delay(50);

	parser.reset();
	haveNewFrame = 0;
	headerDetected = false;
	wasCollecting = false;
	lastFrame = 0;
	LOG_D(TAG, "Setting SX1278 config for Pilotsonde finished (sync %02x)\n", syncByte[0]);
	return res;
}

static void printRaw(const uint8_t *data, int len)
{
	char buf[3*PILOT_FRAMELEN+1];
	if(len > PILOT_FRAMELEN) len = PILOT_FRAMELEN;
	for(int i=0; i<len; i++) snprintf(buf+3*i, 4, "%02X ", data[i]);
	buf[3*len] = 0;
	LOG_D(TAG, "%s\n", buf);
}

// ret: 1=frame ok; 2=frame not usable (CRC error, no fix, implausible values)
static int decodeframe(const uint8_t *data)
{
	printRaw(data, PILOT_FRAMELEN);
	if(!pilotCheckCRC(data)) return 2;
	PilotData p;
	int err = pilotDecode(data, p);
	if(err == PILOT_ERR_NOFIX) { LOG_I(TAG, "no GPS fix (sats %d)\n", p.sats); return 2; }
	if(err != PILOT_OK) return 2;

	SondeData *si = &(sonde.si()->d);
	// No serial number on this sonde: ID from date, hour and frequency (in 10 kHz steps
	// above 400 MHz, e.g. 401.47 MHz -> 147)
	int f10 = (int)((sonde.si()->freq - 400.0) * 100.0 + 0.5);
	if(f10 < 0) f10 = 0;
	if(f10 > 999) f10 = 999;
	snprintf(si->id, sizeof(si->id), "PL%02d%02d%03d", p.dd, p.hh, f10);
	snprintf(si->ser, sizeof(si->ser), "%02d%02d%02d-%02d", p.dd, p.mo, p.yy%100, p.hh);
	si->validID = true;

	si->lat = (float)p.lat;
	si->lon = (float)p.lon;
	si->alt = (float)p.alt;
	si->vs = (float)p.vu;
	si->hs = (float)sqrt(p.ve*p.ve + p.vn*p.vn);
	double dir = atan2(p.ve, p.vn) * (180.0/M_PI);   // heading: from north, clockwise
	if(dir < 0) dir += 360.0;
	si->dir = (float)dir;
	si->sats = p.sats;
	si->validPos = 0x7f;

	uint32_t tt = pilotUnixTime(p);
	si->time = tt;
	si->msec = p.ms;
	si->vframe = tt - 315964800;   // seconds since GPS epoch
	si->frame = si->vframe;
	si->validTime = true;
	LOG_D(TAG, "Pos: %f %f alt %f dir %f vs %f hs %f sats %d\n", si->lat, si->lon, si->alt, si->dir, si->vs, si->hs, si->sats);
	return 1;
}

void Pilot::processPilotdata(uint8_t dt)
{
	for(int i=0; i<8; i++) {
		bool done = parser.pushBit((dt&0x80) ? 1 : 0);
		dt <<= 1;
		if(parser.isCollecting() && !wasCollecting) {
			headerDetected = true;
			int rssi = radio.getRSSI();
			int afc = radio.getAFC();
			LOG_I(TAG, "SYNC%s RSSI=%d AFC=%d\n", parser.inverted ? " (inverted)" : "", rssi, afc);
			sonde.si()->rssi = rssi;
			sonde.si()->afc = afc;
		}
		wasCollecting = parser.isCollecting();
		if(done) haveNewFrame = decodeframe(parser.frame);
	}
}

int Pilot::receive() {
	uint8_t retval = RX_TIMEOUT;
	unsigned long t0 = millis();
	LOG_D(TAG, "Pilot::receive() start at %ld\n", t0);
	// frames come twice a second
	while( millis() - t0 < (locked ? 1100 : SEARCH_MS) + ((retval!=RX_TIMEOUT) ? 1000 : 0) ) {
		uint8_t status = radio.fifoStatus();
		if(status & FIFO_OVERRUN) LOG_W(TAG, "FIFO overflow\n");
		if(status & FIFO_PAYLOAD_READY) radio.clearIRQFlags();
		if(!(status & FIFO_EMPTY)) {
			processPilotdata(radio.readFifoByte());
		} else {
			if(headerDetected) {
				t0 = millis();   // header seen: don't time out
				headerDetected = false;
			}
			if(haveNewFrame) {
				int hnf = haveNewFrame;
				haveNewFrame = 0;
				if(hnf != 1) {
					retval = RX_ERROR;
				} else {
					uint32_t fr = sonde.si()->d.time*2 + sonde.si()->d.msec/500;
					if(fr != lastFrame) {   // new frame
						lastFrame = fr;
						if(!locked) LOG_I(TAG, "locked: offset %d Hz, sync %s\n", ofsStep * OFS_STEP_HZ, syncInverted ? "inverted" : "normal");
						locked = true; missCnt = 0;
						return RX_OK;
					}
				}
			}
			delay(2);
		}
	}
	// show the received signal strength even without a decodable frame (tuning aid)
	sonde.si()->rssi = radio.getRSSI();
	sonde.si()->afc = radio.getAFC();
	LOG_D(TAG, "receive: AFC is %d, RSSI is %.1f\n", (int)radio.getAFC(), radio.getRSSI()/2.0);
	if(retval == RX_TIMEOUT) {
		// nothing at all: keep searching (or, after a lock, give up after 6 misses in a row)
		if(locked && ++missCnt < 6) return retval;
		locked = false; missCnt = 0;
		if(!syncInverted) syncInverted = true;
		else {
			syncInverted = false;
			if(++ofsIdx >= OFS_N) ofsIdx = 0;
			ofsStep = ofsOrder[ofsIdx];
		}
		syncByte[0] = syncInverted ? 0x54 : 0xAB;
		radio.setFrequency(baseFreq + (float)(ofsStep * OFS_STEP_HZ));
		radio.setSyncConf(pilotSetupCfg.sync_cfg, pilotSetupCfg.sync_len, pilotSetupCfg.sync_data);
		radio.startRX();
		parser.reset();
		wasCollecting = false;
	}
	return retval;
}

int Pilot::waitRXcomplete() {
	return 0;
}

Pilot pilot = Pilot();
