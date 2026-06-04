#include <errno.h>
#include <linux/input.h>
#include <string.h>

#include "main.h"

int example_get_uid(vl53lb_ctx_t *ctx)
{
	int rc;

	rc = vl53lb_get_uid(ctx);
	if (rc) {
		DBG_ERR("failed to get uid : %s\n", strerror(errno));
		return rc;
	}
	DBG_LOG("sensor uid=0x%llx\n", ctx->sensor_uid);
	return rc;
}
