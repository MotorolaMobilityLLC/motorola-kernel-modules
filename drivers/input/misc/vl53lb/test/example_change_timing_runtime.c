#include <errno.h>
#include <linux/input.h>
#include <string.h>

#include "main.h"

int example_change_timing_runtime(vl53lb_ctx_t *ctx)
{
	int rc;
	struct vl53lb_param range_mode;
	struct vl53lb_param detection;
	struct vl53lb_param default_timing;
	struct vl53lb_param new_timing;
	struct vl53lb_range_data range_data = { 0 };

	/* continuous mode */
	range_mode.id = RANGE_MODE;
	range_mode.u.range_mode = 0;
	rc = vl53lb_set_param(ctx, &range_mode);
	if (rc)
		return rc;

	/* disable threshold */
	detection.id = DETECTION_THD;
	detection.u.detection_thd.distance_check_mode = 0xFF;
	rc = vl53lb_set_param(ctx, &detection);
	if (rc)
		return rc;

	/* initial timing (keep same as default 30Hz example to be clear) */
	default_timing.id = RANGE_TIMING;
	default_timing.u.range_timing.range_rate_hz = 30;
	default_timing.u.range_timing.integration_time_us = 28300;
	rc = vl53lb_set_param(ctx, &default_timing);
	if (rc)
		return rc;

	/* new timing to apply at loop==50 */
	new_timing = default_timing;
	new_timing.u.range_timing.range_rate_hz = 10;
	new_timing.u.range_timing.integration_time_us = 10000;

	rc = vl53lb_start_ranging(ctx);
	if (rc)
		return rc;

	if (ctx->fd_input >= 0) {
		struct input_absinfo abs_info;
		if (ioctl(ctx->fd_input, EVIOCGABS(ABS_SPAD_COUNT_STATUS), &abs_info) == 0) {
			range_data.spad_count = (abs_info.value >> 16) & 0xFFFF;
		}
		if (ioctl(ctx->fd_input, EVIOCGABS(ABS_DMAX_FRAC_BITS), &abs_info) == 0) {
			range_data.rtn_rate_fractional_bits = abs_info.value & 0xFFFF;
		}
	}

	for (int loop = 0; loop < ctx->max_loop; loop++) {
		if (ctx->fd_input < 0) {
			rc = vl53lb_get_result(ctx, &range_data);
			if (rc)
				break;
			print_range_data(&range_data);
		} else {
			rc = read_input_event(ctx, &range_data);
			if (rc)
				break;
		}

		if (loop == 50) {
			rc = vl53lb_set_param(ctx, &new_timing);
			if (rc) {
				DBG_ERR("failed to change timing budget : %s\n", strerror(errno));
				break;
			}
		}
	}

	vl53lb_stop_ranging(ctx);
	return rc;
}