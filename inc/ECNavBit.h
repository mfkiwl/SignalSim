//----------------------------------------------------------------------
// ECNavBit.h:
//   Declaration of navigation bit synthesis class for Galileo C/NAV
//
//          Copyright (C) 2020-2029 by Jun Mo, All rights reserved.
//
//----------------------------------------------------------------------

#ifndef __ECNAV_BIT_H__
#define __ECNAV_BIT_H__

#include "NavBit.h"

class ECNavBit : public NavBit
{
public:
	ECNavBit();
	~ECNavBit();

	int GetFrameData(GNSS_TIME StartTime, int svid, int Param, int *NavBits);
	int SetEphemeris(int svid, PGPS_EPHEMERIS Eph) { return 0; }
	int SetAlmanac(GPS_ALMANAC Alm[]) { return 0; }
	int SetIonoUtc(PIONO_PARAM IonoParam, PUTC_PARAM UtcParam) { return 0; }

private:
	static const int SyncPattern[16];

	unsigned char GalConvolutionEncode(unsigned char &ConvEncodeBits, unsigned int &EncodeWord);
};

#endif // __ECNAV_BIT_H__
