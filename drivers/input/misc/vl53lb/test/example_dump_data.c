#include <errno.h>
#include <linux/input.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

#include "main.h"

static int wait_until_enabled(vl53lb_ctx_t *ctx)
{
	int rc;
	uint32_t enabled = 0;

	for (;;) {
		rc = vl53lb_get_enabled(ctx, &enabled);
		if (rc) {
			DBG_ERR("failed to get range enabled status: %d\n", rc);
			return rc;
		}

		if (enabled)
			return 0;

		sleep(1);
	}
}

static int create_debug_folder(vl53lb_ctx_t *ctx)
{
	time_t now;
	struct tm tm_info;
	char time_str[32];
	int ret;

	now = time(NULL);
	if (now == (time_t)-1) {
		DBG_ERR("failed to get current time\n");
		return -1;
	}

	if (!localtime_r(&now, &tm_info)) {
		DBG_ERR("failed to convert local time\n");
		return -1;
	}

	if (strftime(time_str, sizeof(time_str), "%Y-%m-%d_%H_%M_%S", &tm_info) == 0) {
		DBG_ERR("failed to format time string\n");
		return -1;
	}

	ret = snprintf(ctx->debug_folder, sizeof(ctx->debug_folder), "debug_%s", time_str);
	if (ret < 0 || ret >= (int)sizeof(ctx->debug_folder)) {
		DBG_ERR("debug folder path is too long\n");
		return -1;
	}

	if (mkdir(ctx->debug_folder, 0755) && errno != EEXIST) {
		DBG_ERR("failed to create debug folder %s: %s\n", ctx->debug_folder,
			strerror(errno));
		return -1;
	}

	return 0;
}

static int dump_static_debug_info(vl53lb_ctx_t *ctx)
{
	int rc;

	rc = vl53lb_write_nvm_cal(ctx);
	if (rc) {
		DBG_ERR("failed to write nvm cal data: %d\n", rc);
		return rc;
	}

	rc = vl53lb_write_config(ctx);
	if (rc) {
		DBG_ERR("failed to write config data: %d\n", rc);
		return rc;
	}

	rc = vl53lb_write_adaptive_buf(ctx);
	if (rc) {
		DBG_ERR("failed to write adaptive buffer: %d\n", rc);
		return rc;
	}

	return 0;
}

static int dump_raw_until_disabled(vl53lb_ctx_t *ctx)
{
	int rc;
	uint32_t enabled = 0;
	const struct timespec ts = { .tv_sec = 0, .tv_nsec = 100 * 1000 * 1000 };

	for (;;) {
		rc = vl53lb_write_raw_data(ctx);
		if (rc < 0) {
			DBG_ERR("failed to write raw data: %d\n", rc);
			return rc;
		}

		rc = vl53lb_get_enabled(ctx, &enabled);
		if (rc) {
			DBG_ERR("failed to get range enabled status: %d\n", rc);
			return rc;
		}

		if (!enabled) {
			rc = vl53lb_write_raw_data(ctx);
			if (rc < 0) {
				DBG_ERR("failed to write raw data: %d\n", rc);
				return rc;
			}
			return 0;
		}

		nanosleep(&ts, NULL);
	}
}

int example_dump_data(vl53lb_ctx_t *ctx)
{
	int rc;

	if (!ctx)
		return -1;

	DBG_LOG("Please run the command to enable debugging first. 1: only dump raw data 2: Dump raw data and print hex\n\n");
	DBG_LOG("echo \"1\" | sudo tee "
		"/sys/devices/platform/soc/fe804000.i2c/i2c-1/1-0029/input/input4/debug\n\n");

	for (;;) {
		DBG_LOG("Waiting for starting ranging...\n\n");
		rc = wait_until_enabled(ctx);
		if (rc)
			return rc;

		rc = create_debug_folder(ctx);
		if (rc)
			return rc;

		DBG_LOG("Dumping data...\n\n");
		rc = dump_static_debug_info(ctx);
		if (rc)
			return rc;

		rc = dump_raw_until_disabled(ctx);
		if (rc)
			return rc;
	}
}
