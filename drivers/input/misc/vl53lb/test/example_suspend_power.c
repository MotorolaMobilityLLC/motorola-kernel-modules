#include <errno.h>
#include <linux/input.h>
#include <string.h>

#include "main.h"

int example_set_suspend_power(vl53lb_ctx_t *ctx)
{
	int rc;

	rc = vl53lb_set_suspend_power(ctx);
	if (rc) {
		DBG_ERR("failed to set suspend_power : %s\n", strerror(errno));
		return rc;
	}
	DBG_LOG("set suspend power=%d\n", ctx->suspend_power);
	return rc;
}
