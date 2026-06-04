#include <errno.h>
#include <linux/input.h>
#include <string.h>

#include "main.h"

int example_get_params(vl53lb_ctx_t *ctx)
{
	int rc;
	uint32_t enabled;
	struct vl53lb_param range_mode = { 0 };
	struct vl53lb_param distance_mode = { 0 };
	struct vl53lb_param detection = { 0 };
	struct vl53lb_param timing = { 0 };

	rc = vl53lb_get_enabled(ctx, &enabled);
	if (rc) {
		DBG_ERR("failed to get enabled : %s\n", strerror(errno));
		return rc;
	}
	DBG_LOG("enable=%u\n", enabled);

	range_mode.id = RANGE_MODE;
	rc = vl53lb_get_param(ctx, &range_mode);
	if (rc) {
		DBG_ERR("failed to get range_mode : %s\n", strerror(errno));
		return rc;
	}
	DBG_LOG("range_mode=%u\n", range_mode.u.range_mode);

	distance_mode.id = DISTANCE_MODE;
	rc = vl53lb_get_param(ctx, &distance_mode);
	if (rc) {
		DBG_ERR("failed to get distance_mode : %s\n", strerror(errno));
		return rc;
	}
	DBG_LOG("distance_mode=%u\n", distance_mode.u.distance_mode);

	timing.id = RANGE_TIMING;
	rc = vl53lb_get_param(ctx, &timing);
	if (rc)
		return rc;
	DBG_LOG("timing=[%u, %u]\n", range_mode.u.range_timing.range_rate_hz,
		range_mode.u.range_timing.integration_time_us);

	detection.id = DETECTION_THD;
	rc = vl53lb_get_param(ctx, &detection);
	if (rc)
		return rc;
	DBG_LOG("distance detection=[%u, %u]\n", range_mode.u.detection_thd.distance_low_mm,
		range_mode.u.detection_thd.distance_high_mm);

	return rc;
}