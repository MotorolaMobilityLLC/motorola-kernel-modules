#include <errno.h>
#include <linux/input.h>
#include <string.h>

#include "main.h"

int example_set_sampling_period(vl53lb_ctx_t *ctx)
{
	int rc;
	int sample_period = 0;
	struct vl53lb_range_data range_data = { 0 };

	/* input sample_period */
	while (1) {
		DBG_LOG("please input sample_period(ms)\n");
		fflush(stdout);
		if (scanf("%d", &sample_period) == 1) {
			break;
		}
		int c;
		while ((c = getchar()) != '\n' && c != EOF) {
		}
	}

	rc = vl53lb_sensor_init(ctx);
	if (rc)
		return rc;

	/* start ranging with the previous setting */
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
			rc = vl53lb_set_delay(ctx, sample_period);
			if (rc) {
				DBG_ERR("failed to set sample_period : %s\n", strerror(errno));
				break;
			}
		}
	}

	vl53lb_stop_ranging(ctx);
	return rc;
}
