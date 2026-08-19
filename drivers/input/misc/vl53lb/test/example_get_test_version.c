#include <errno.h>
#include <linux/input.h>
#include <string.h>

#include "main.h"

int example_get_test_version(vl53lb_ctx_t *ctx)
{
	int rc;
	uint32_t v;

	rc = vl53lb_get_test_version(ctx);
	if (rc) {
		DBG_ERR("failed to get test version : %s\n", strerror(errno));
		return rc;
	}
	DBG_LOG("test version=0x%08x\n", ctx->test_version);

	v = ctx->test_version;
	DBG_LOG("    Test_Program_FMT_Major: %u\n", (v >> 29) & 0x7);
	DBG_LOG("    Test_Program_FMT_Minor: %u\n", (v >> 24) & 0x1F);
	DBG_LOG("    Map_Major: %u\n", (v >> 21) & 0x7);
	DBG_LOG("    Map_Minor: %u\n", (v >> 16) & 0x1F);
	DBG_LOG("    Year: %u\n", (v >> 12) & 0xF);
	DBG_LOG("    Month: %u\n", (v >> 8) & 0xF);
	DBG_LOG("    Day: %u\n", (v >> 3) & 0x1F);
	DBG_LOG("    Module_Date_Phase: %u\n", (v >> 0) & 0x7);

	return rc;
}
