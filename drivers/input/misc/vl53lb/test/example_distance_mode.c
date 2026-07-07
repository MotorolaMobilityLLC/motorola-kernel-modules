#include <errno.h>
#include <linux/input.h>
#include <string.h>

#include "main.h"

int example_get_distance_mode(vl53lb_ctx_t *ctx)
{
	int rc;
	struct vl53lb_param distance_mode;
	distance_mode.id = DISTANCE_MODE;
	rc = vl53lb_get_param(ctx, &distance_mode);
	if (rc) {
		DBG_ERR("failed to get distance_mode : %s\n", strerror(errno));
		return rc;
	}
	DBG_LOG("distance_mode=%u\n", distance_mode.u.distance_mode);
	return 0;
}

int example_set_distance_mode(vl53lb_ctx_t *ctx)
{
	int rc;
	struct vl53lb_param distance_mode;
	struct vl53lb_range_data range_data = { 0 };

	rc = vl53lb_sensor_init(ctx);
	if (rc)
		return rc;

	distance_mode.id = DISTANCE_MODE;
	distance_mode.u.distance_mode = ctx->distance_mode;

	rc = vl53lb_set_param(ctx, &distance_mode);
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