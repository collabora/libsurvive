#include "../survive_internal.h"
#include "../driver_vive.h"
#include "../survive_default_devices.h"
#include "test_case.h"
#include <stdio.h>
#include <string.h>

// Regression tests for device-chosen input reaching memory without bounds checks: the
// config string (feature reports -> inflate -> survive_load_htc_config_format), raw
// lightcap sensor ids, and the watchman packet size byte.
//
// The overflows these guard against are only observable when the test binary is built
// with a sanitizer; configure with -DUSE_ASAN=ON. Without one these tests still check
// the observable values (sensor_ct cap, lightcap return value).

// A device-chosen config with 40 model points used to walk past the fixed 32 * 3 float
// allocation in ParsePoints and inflate so->sensor_ct past SENSORS_PER_OBJECT.
static int build_oversized_config(char *cfg, int extra_points) {
	int n = sprintf(cfg, "{\"modelPoints\":[");
	for (int i = 0; i < extra_points; i++)
		n += sprintf(cfg + n, "[0,0,0]%s", i == extra_points - 1 ? "" : ",");
	n += sprintf(cfg + n, "],\"modelNormals\":[");
	for (int i = 0; i < extra_points; i++)
		n += sprintf(cfg + n, "[0,0,1]%s", i == extra_points - 1 ? "" : ",");
	n += sprintf(cfg + n, "],\"channelMap\":[100,200,300]}");
	return n;
}

TEST(HostileInput, ConfigBounds) {
	SurviveContext ctx = {0};
	SurviveObject so = {0};
	so.ctx = &ctx;

	char cfg[4096];
	build_oversized_config(cfg, 40);
	survive_load_htc_config_format(&so, cfg, strlen(cfg));

	// Pre-fix: sensor_ct was driven to 40 by the device string and points past the
	// 32-entry arrays were written. Post-fix: parsing clamps at SENSORS_PER_OBJECT and
	// out-of-range channelMap indices are ignored.
	ASSERT_EQ(so.sensor_ct <= SENSORS_PER_OBJECT, 1);

	if (so.channel_map) {
		for (int i = 0; i < 32; i++) {
			if (so.channel_map[i] != -1) {
				fprintf(stderr, "channel_map[%d] was written from an out-of-range index\n", i);
				return survive_test_assert();
			}
		}
	}
	return 0;
}

// Raw lightcap packets carry an unvalidated sensor id (up to 253 via the POP1 path in
// driver_vive.c). handle_lightcap used to write last_pulse_times[id] while
// lh_version == -1 regardless of the id.
TEST(HostileInput, LightcapSensorIdBound) {
	SurviveContext ctx = {0};
	ctx.lh_version = -1;
	SurviveObject so = {0};
	so.ctx = &ctx;

	LightcapElement le = {0};
	le.sensor_id = SENSORS_PER_OBJECT + 1; // 33; drivers can deliver up to 253
	le.length = 4000;					 // in the OOTX pulse-length window
	le.timestamp = 100;

	ASSERT_EQ(handle_lightcap(&so, &le), false);
	return 0;
}

// The watchman size byte is device-chosen; readdata[1] == 0 used to underflow
// payloadSize to 255 and send payloadEndPtr 250+ bytes past the 64-byte packet buffer.
TEST(HostileInput, WatchmanPayloadSizeClamped) {
	SurviveContext ctx = {0};
	static uint64_t fake_driver[1024] = {0};
	SurviveObject so = {0};
	so.ctx = &ctx;
	so.driver = fake_driver;
	memcpy(so.codename, "WW0", 4);

	uint8_t pkt[64] = {0};
	pkt[0] = 0xff; // time MSB
	pkt[1] = 0x00; // size byte: 0 - 1 underflowed to 255
	pkt[2] = 0x00; // time LSB
	pkt[3] = 0x08; // v2 flags: has IMU data, so the payload is walked to payloadEndPtr

	survive_handle_watchman(&so, 0, pkt, sizeof(pkt));
	return 0;
}
