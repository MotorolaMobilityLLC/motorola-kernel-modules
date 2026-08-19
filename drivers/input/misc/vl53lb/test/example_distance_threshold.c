#include <errno.h>
#include <linux/input.h>
#include <string.h>

#include "main.h"

int example_set_threshold(vl53lb_ctx_t *ctx)
{
	int rc;
	struct vl53lb_param detection = { 0 };
	struct vl53lb_range_data range_data = { 0 };

	rc = vl53lb_sensor_init(ctx);
	if (rc)
		return rc;

	detection.id = DETECTION_THD;
	detection.u.detection_thd = ctx->detection_thd;
	rc = vl53lb_set_param(ctx, &detection);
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

int example_get_threshold(vl53lb_ctx_t *ctx)
{
	int rc;
	struct vl53lb_param detection = { 0 };
	detection.id = DETECTION_THD;
	rc = vl53lb_get_param(ctx, &detection);
	if (rc) {
		DBG_ERR("failed to get detection threshold : %s\n", strerror(errno));
		return rc;
	}
	DBG_LOG("threshold: enable=%u, distance_mode=%u, distance_select=%u, "
		"pk_rate_mode=%u, notify_no_target=%u\n",
		detection.u.detection_thd.enable, detection.u.detection_thd.distance_mode,
		detection.u.detection_thd.distance_select, detection.u.detection_thd.pk_rate_mode,
		detection.u.detection_thd.notify_no_target);
	DBG_LOG("           distance[%u, %u], pk_rate[%.3f, %.3f]kcps, "
		"snr>%u\n",
		detection.u.detection_thd.distance_low_mm,
		detection.u.detection_thd.distance_high_mm,
		detection.u.detection_thd.pk_rate_low * 1000.f / RATE_SCALE_FACTOR,
		detection.u.detection_thd.pk_rate_high * 1000.f / RATE_SCALE_FACTOR,
		detection.u.detection_thd.snr_threshold);
	return 0;
}

int example_distance_threshold(vl53lb_ctx_t *ctx)
{
	int rc;
	struct vl53lb_param range_mode;
	struct vl53lb_param detection = { 0 };
	struct vl53lb_param timing = { 0 };
	struct vl53lb_range_data range_data = { 0 };

	rc = vl53lb_sensor_init(ctx);
	if (rc)
		return rc;

	/* autonomous mode */
	range_mode.id = RANGE_MODE;
	range_mode.u.range_mode = 1;
	rc = vl53lb_set_param(ctx, &range_mode);
	if (rc)
		return rc;

	/* 5ms @10Hz */
	timing.id = RANGE_TIMING;
	timing.u.range_timing.range_rate_hz = 10;
	timing.u.range_timing.integration_time_us = 5000;
	rc = vl53lb_set_param(ctx, &timing);
	if (rc)
		return rc;

	/* distance threshold: [5, 800] */
	detection.id = DETECTION_THD;
	detection.u.detection_thd.enable = 1;
	detection.u.detection_thd.distance_mode = 0;
	detection.u.detection_thd.distance_low_mm = 5;
	detection.u.detection_thd.distance_high_mm = 800;
	rc = vl53lb_set_param(ctx, &detection);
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
	vl53lb_reset_config(ctx);

	return rc;
}
