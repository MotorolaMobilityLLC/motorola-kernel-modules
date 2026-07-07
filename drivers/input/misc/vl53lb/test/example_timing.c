
#include <linux/input.h>

#include "main.h"

int example_get_timing(vl53lb_ctx_t *ctx)
{
	int rc;
	struct vl53lb_param timing;
	timing.id = RANGE_TIMING;
	rc = vl53lb_get_param(ctx, &timing);
	if (rc)
		return rc;
	DBG_LOG("timing=[%u, %u]\n", timing.u.range_timing.integration_time_us,
		timing.u.range_timing.range_rate_hz);
	return 0;
}

int example_set_timing(vl53lb_ctx_t *ctx)
{
	int rc;
	struct vl53lb_param timing;
	struct vl53lb_range_data range_data = { 0 };

	rc = vl53lb_sensor_init(ctx);
	if (rc)
		return rc;

	timing.id = RANGE_TIMING;
	if (ctx->range_rate_hz == 0 || ctx->integration_time_us == 0) {
		rc = vl53lb_get_param(ctx, &timing);
		if (rc)
			return rc;
	}
	if (ctx->range_rate_hz > 0) {
		timing.u.range_timing.range_rate_hz = ctx->range_rate_hz;
	} else {
		DBG_LOG("set range_rate(%uHz)\n", timing.u.range_timing.range_rate_hz);
	}
	if (ctx->integration_time_us > 0) {
		timing.u.range_timing.integration_time_us = ctx->integration_time_us;
	} else {
		DBG_LOG("set integration_time(%uus)\n", timing.u.range_timing.integration_time_us);
	}

	rc = vl53lb_set_param(ctx, &timing);
	if (rc)
		return rc;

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
		vl53lb_do_flush(ctx);
	}

	for (int i = 0; i < ctx->max_loop; i++) {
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
	}

	vl53lb_stop_ranging(ctx);
	return rc;
}