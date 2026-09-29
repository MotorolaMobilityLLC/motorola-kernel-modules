/**
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.

 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 *******************************************************************************
 */

#include <fcntl.h>
#include <getopt.h>
#include <linux/input.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <dirent.h>

#include "main.h"

/* -------------------------------------------------------------------------- */
/*  Types                                                                     */
/* -------------------------------------------------------------------------- */

typedef struct {
	int dev_num;
	bool enable_event;
	int test_case;
	bool use_gpio2;
#ifdef MOT_DRV_TOF
	bool has_aim;
	char aim_dist[128];
#endif
} cmd_options_t;

static vl53lb_ctx_t g_ctx = {
	.fd_dev = -1,
	.fd_input = -1,
	.fd_debug = -1,
	.use_gpio2 = 0,
	.xtalk_ready = false,
	.dev_name = "vl53lb",
	.event_path = "",
	.sysfs_path = "",
	.debug_folder = "",
};

/* -------------------------------------------------------------------------- */
/*  device functions                                            */
/* -------------------------------------------------------------------------- */

static int vl53lb_open_device(vl53lb_ctx_t *ctx)
{
	char dev_path[256];

	snprintf(dev_path, sizeof(dev_path), "/dev/%s", ctx->dev_name);
	ctx->fd_dev = open(dev_path, O_RDWR);
	if (ctx->fd_dev < 0) {
		DBG_ERR("failed to open %s\n", dev_path);
		return -1;
	}
	DBG_LOG("open %s\n", dev_path);
	return 0;
}

static void vl53lb_close_device(vl53lb_ctx_t *ctx)
{
	if (ctx->fd_dev >= 0) {
		close(ctx->fd_dev);
		ctx->fd_dev = -1;
	}
}

static void vl53lb_close_input(vl53lb_ctx_t *ctx)
{
	if (ctx->fd_input >= 0) {
		close(ctx->fd_input);
		ctx->fd_input = -1;
	}
}

static int vl53lb_open_input(vl53lb_ctx_t *ctx)
{
	char name[256];

	ctx->fd_input = open(ctx->event_path, O_RDONLY);
	if (ctx->fd_input < 0) {
		DBG_ERR("failed to open %s\n", ctx->event_path);
		return -1;
	}

	DBG_LOG("open %s\n", ctx->event_path);
	if (ioctl(ctx->fd_input, EVIOCGNAME(sizeof(name)), name) == 0) {
		DBG_LOG("input device name: %s\n", name);
	}
	return 0;
}

static void vl53lb_close_debug(vl53lb_ctx_t *ctx)
{
	if (ctx->fd_debug >= 0) {
		close(ctx->fd_debug);
		ctx->fd_debug = -1;
	}
}

static int vl53lb_find_input_event_path(vl53lb_ctx_t *ctx)
{
	DIR *dir = NULL;
	DIR *subdir = NULL;
	struct dirent *entry;
	struct dirent *subentry;
	char dev_name_path[256];
	char dev_name[256];
	FILE *fp = NULL;
	int ret = -1;

	dir = opendir("/sys/class/input");
	if (!dir) {
		DBG_ERR("failed to open /sys/class/input\n");
		return -1;
	}

	while ((entry = readdir(dir)) != NULL) {
		if (strncmp(entry->d_name, "input", 5) != 0)
			continue;

		snprintf(dev_name_path, sizeof(dev_name_path), "/sys/class/input/%s/device/name",
			 entry->d_name);
		fp = fopen(dev_name_path, "r");
		if (!fp)
			continue;

		if (fgets(dev_name, sizeof(dev_name), fp) != NULL) {
			dev_name[strcspn(dev_name, "\n")] = '\0';

			if (strcmp(dev_name, ctx->dev_name) == 0) {
				fclose(fp);
				fp = NULL;

				snprintf(ctx->sysfs_path, sizeof(ctx->sysfs_path),
					 "/sys/class/input/%s", entry->d_name);

				subdir = opendir(ctx->sysfs_path);
				if (!subdir) {
					DBG_ERR("failed to open %s\n", ctx->sysfs_path);
					ret = -1;
					goto out;
				}

				while ((subentry = readdir(subdir)) != NULL) {
					if (strncmp(subentry->d_name, "event", 5) == 0) {
						snprintf(ctx->event_path, sizeof(ctx->event_path),
							 "/dev/input/%s", subentry->d_name);
						ret = 0;
						goto out;
					}
				}
				DBG_ERR("matched device \"%s\" but no event node found\n",
					ctx->dev_name);
				ret = -1;
				goto out;
			}
		}

		fclose(fp);
		fp = NULL;
	}

out:
	if (fp)
		fclose(fp);
	if (subdir)
		closedir(subdir);
	if (dir)
		closedir(dir);

	return ret;
}

static int vl53lb_open_debug(vl53lb_ctx_t *ctx)
{
	char name[256];

	if (strlen(ctx->sysfs_path) > 0) {
		strcpy(name, ctx->sysfs_path);
		strcat(name, "/debug");
		ctx->fd_debug = open(name, O_RDWR);
		if (ctx->fd_debug < 0) {
			DBG_ERR("failed to open %s\n", name);
			ctx->debug = 0;
			return -1;
		}
		DBG_LOG("open %s\n", name);
	}

	return 0;
}

/* -------------------------------------------------------------------------- */
/*  Command-line parsing and usage                                            */
/* -------------------------------------------------------------------------- */
static void print_usage(const char *prog)
{
	DBG_LOG("\n");
	DBG_LOG("Usage:\n");
	DBG_LOG("  %s [options]\n", prog);
	DBG_LOG("\n");
	DBG_LOG("Options:\n");
#ifdef MOT_DRV_TOF
	DBG_LOG("  -a <dist>               Set the aim distance of the current environment(for onsite testing)\n");
#endif
	DBG_LOG("  -d <num>                Select VL53LB device nabme (e.g. 0 => vl53lb0)\n");
	DBG_LOG("  -e                      Enable input event handling\n");
	DBG_LOG("  -g <0|1>                Enable use of GPIO2 to start/stop ranging (1 = "
		"enable)\n");
	DBG_LOG("\n");
	DBG_LOG("  -t <num>                Select demo / test case:\n");
	DBG_LOG("                            4 : Get sensor's test version\n");
	DBG_LOG("                            5 : Get sensor's UID\n");
	DBG_LOG("                            6 : Distance threshold demo       [100, 300]\n");
	DBG_LOG("                            7 : Change timing budget at runtime\n");
	DBG_LOG("                            8 : Set sampling period\n");
	DBG_LOG("                            9 : Read current parameters\n");
	DBG_LOG("\n");
	DBG_LOG("  -P <mode>               Set suspend power mode:\n");
	DBG_LOG("                            0           : ULP        (set mode)\n");
	DBG_LOG("                            1           : Retention  (set mode)\n");
	DBG_LOG("                            2           : SW standby (set mode)\n");
	DBG_LOG("\n");
	DBG_LOG("  -T[<time,rate>]         Get / set timing configuration:\n");
	DBG_LOG("                            No argument : get timing\n");
	DBG_LOG("                            time,rate   : set timing\n");
	DBG_LOG("                                         time = integration_time_us\n");
	DBG_LOG("                                         rate = ranging_rate_hz\n");
	DBG_LOG("\n");
	DBG_LOG("  -D[<mode>]              Get / set distance mode:\n");
	DBG_LOG("                            No argument : get distance mode\n");
	DBG_LOG("                            0           : SHORT   (set mode)\n");
	DBG_LOG("                            1           : MEDIUM  (set mode)\n");
	DBG_LOG("                            2           : LONG    (set mode)\n");
	DBG_LOG("\n");
	DBG_LOG("  "
		"-R[<enable,dist_mode,dist_sel,pk_mode,dist_lo,dist_hi,pk_lo,pk_hi,snr,notify>]\n");
	DBG_LOG("                          Get/set threshold configuration:\n");
	DBG_LOG("                            No argument : get threshold\n");
	DBG_LOG("                            enable      : 0=disable, 1=enable\n");
	DBG_LOG("                            dist_mode   : check mode, integer in range [0, 6]\n");
	DBG_LOG("                            dist_sel    : 0=median range, 1=min range\n");
	DBG_LOG("                            pk_mode     : check mode, integer in range [0, 6]\n");
	DBG_LOG("                              0         : IN_WINDOW\n");
	DBG_LOG("                              1         : OUT_OF_WINDOW\n");
	DBG_LOG("                              2         : LESS_OR_EQUAL_MIN\n");
	DBG_LOG("                              3         : GREATER_THAN_MAX\n");
	DBG_LOG("                              4         : EQUAL_MIN\n");
	DBG_LOG("                              5         : NOT_EQUAL_MIN\n");
	DBG_LOG("                              6         : NO_TARGET\n");
	DBG_LOG("                            dist_lo     : distance low threshold in mm\n");
	DBG_LOG("                            dist_hi     : distance high threshold in mm\n");
	DBG_LOG("                            pk_lo       : peak rate low threshold in KCPS "
		"(float)\n");
	DBG_LOG("                            pk_hi       : peak rate high threshold in KCPS "
		"(float)\n");
	DBG_LOG("                            snr         : SNR threshold (float)\n");
	DBG_LOG("                            notify      : enable / disable notification if no "
		"target\n");
	DBG_LOG("                              0         : disable notification\n");
	DBG_LOG("                              1         : enable notification\n");
	DBG_LOG("\n");
	DBG_LOG("  -X[<mode>]              Xtalk calibration:\n");
	DBG_LOG("                            No argument : run default calibration (mode = 0x7)\n");
	DBG_LOG("                            <mode>      : bitfield: bit0=SHORT, bit1=MEDIUM, "
		"bit2=LONG\n");
	DBG_LOG("\n");
	DBG_LOG("  -M <num>                Number of measurements (loop count)\n");
	DBG_LOG("\n");
	DBG_LOG("Calibration file handling:\n");
	DBG_LOG("  -c[<file>]              Read adaptive xtalk buffer and write json file\n");
	DBG_LOG("  -C <file>               Load calibration from binary file and program "
		"driver\n");
	DBG_LOG("  -l \"<bin json>\"         Convert calibration binary file to JSON file\n");
	DBG_LOG("  -L \"<json bin>\"         Convert calibration JSON file to binary file\n");
	DBG_LOG("\n");
	DBG_LOG("Dump data:\n");
	DBG_LOG("  -O                      Set debug=1 and start ranging first and then dump "
		"data\n");
	DBG_LOG("  -s <num>                Specify debug mode\n");
	DBG_LOG("                            num         : debug mode, integer in range [0, 1]\n");
	DBG_LOG("                              0         : disable debug\n");
	DBG_LOG("                              1         : dump data\n");
	DBG_LOG("\n");
	DBG_LOG("Help:\n");
	DBG_LOG("  -h                      Show this help and exit\n");
	DBG_LOG("\n");
	DBG_LOG("Example:\n");
	DBG_LOG("  sudo build/test                 Run default ranging\n");
	DBG_LOG("  sudo build/test -T              Get timing mode\n");
	DBG_LOG("  sudo build/test -T28300,30      Set 28.3ms@30Hz timing configure\n");
	DBG_LOG("  sudo build/test -D              Get distance mode\n");
	DBG_LOG("  sudo build/test -D0             Set short distance\n");
	DBG_LOG("  sudo build/test -X              Run xtalk calibration at short/medium/long "
		"distance mode\n");
	DBG_LOG("  sudo build/test -l \"vl53lb_cal_data.bin vl53lb_cal_data.json\"\n");
	DBG_LOG("  sudo build/test -R                       Get threshold\n");
	DBG_LOG("  sudo build/test -R1,0,0,0,10,800,0,0,0,0 Set threshold\n");
	DBG_LOG("  sudo build/test -O                       Dump data while another application is "
		"ranging\n");
	DBG_LOG("  sudo build/test -s1 -X                   Dump data for calibration\n");
	DBG_LOG("\n");
}

static int parse_two_ints(const char *str, int *a, int *b)
{
	char tmp[64] = { 0 };
	strcpy(tmp, str);
	char *comma = strchr(tmp, ',');
	if (comma) {
		*comma = '\0';
	}
	*a = atoi(tmp);
	if (!comma)
		return -1;
	*b = atoi(comma + 1);
	return 0;
}

static int parse_threshold(const char *str, struct vl53lb_detection_thd *thd)
{
	char tmp[128] = { 0 };
	char *token;
	char *saveptr = NULL;
	int index = 0;

	strcpy(tmp, str);
	for (token = strtok_r(tmp, ",", &saveptr); token != NULL;
	     token = strtok_r(NULL, ",", &saveptr)) {
		switch (index) {
		case 0:
			thd->enable = (uint8_t)atoi(token);
			break;
		case 1:
			thd->distance_mode = (uint8_t)atoi(token);
			break;
		case 2:
			thd->distance_select = (uint8_t)atoi(token);
			break;
		case 3:
			thd->pk_rate_mode = (uint8_t)atoi(token);
			break;
		case 4:
			thd->distance_low_mm = (uint16_t)atoi(token);
			break;
		case 5:
			thd->distance_high_mm = (uint16_t)atoi(token);
			break;
		case 6:
			thd->pk_rate_low = (uint32_t)(atof(token) * RATE_SCALE_FACTOR / 1000.f);
			break;
		case 7:
			thd->pk_rate_high = (uint32_t)(atof(token) * RATE_SCALE_FACTOR / 1000.f);
			break;
		case 8:
			thd->snr_threshold = (uint16_t)(atof(token) * SNR_SCALE_FACTOR);
			break;
		case 9:
			thd->notify_no_target = (uint16_t)atoi(token);
			break;
		default:
			break;
		}
		index++;
	}

	return 0;
}

static int parse_options(int argc, char **argv, cmd_options_t *opt, vl53lb_ctx_t *ctx)
{
	int option;

	opt->dev_num = -1;
	opt->enable_event = false;
	opt->test_case = 51;
	opt->use_gpio2 = false;
#ifdef MOT_DRV_TOF
	opt->has_aim = false;
	opt->aim_dist[0] = '\0';
#endif //MOT_DRV_TOF
	ctx->range_rate_hz = 30;
	ctx->integration_time_us = 28300;
	ctx->max_loop = 100;
	ctx->distance_mode = 0;
	ctx->cal_mode = 0x7;
	memset(&ctx->detection_thd, 0, sizeof(ctx->detection_thd));
	strcpy(ctx->cal_filename, "vl53lb_cal_data.bin");
	strcpy(ctx->char_filename, "vl53lb_cal_char.bin");
	strcpy(ctx->adaptive_xtalk_filename, "vl53lb_adaptive_xtalk.json");

#ifdef MOT_DRV_TOF
	while ((option = getopt(argc, argv, "a:C:c::D::d:eg:l:L:M:P:R::Os:T::t:X::h")) != -1) {
#else
	while ((option = getopt(argc, argv, "C:c::D::d:eg:l:L:M:P:R::Os:T::t:X::h")) != -1) {
#endif //MOT_DRV_TOF
		switch (option) {
#ifdef MOT_DRV_TOF
		case 'a': {
			if (optarg) {
				opt->has_aim = true;
				strncpy(opt->aim_dist, optarg, sizeof(opt->aim_dist) - 1);
				opt->aim_dist[sizeof(opt->aim_dist) - 1] = '\0';
				DBG_LOG("aim distance: %s\n", opt->aim_dist);
			}
			break;
		}
#endif //MOT_DRV_TOF
		case 'd': {
			int id = atoi(optarg);
			if (id > 0) {
				opt->dev_num = id;
				snprintf(ctx->dev_name, sizeof(ctx->dev_name), "vl53lb%d", id);
			}
			DBG_LOG("device name: %s\n", ctx->dev_name);
			break;
		}
		case 'g': {
			int g = atoi(optarg);
			opt->use_gpio2 = (g != 0);
			DBG_LOG("use gpio2: %d\n", opt->use_gpio2 ? 1 : 0);
			break;
		}
		case 'e': {
			opt->enable_event = true;
			break;
		}
		case 't': {
			opt->test_case = atoi(optarg);
			if (opt->test_case > 50) {
				opt->test_case = 51;
			}
			DBG_LOG("test case: %d\n", opt->test_case);
			break;
		}
		case 'X': {
			if (optarg) {
				ctx->cal_mode = (uint8_t)atoi(optarg);
			}
			opt->test_case = 55;
			DBG_LOG("calibration mode: %u\n", ctx->cal_mode);
			break;
		}
		case 'T': {
			if (optarg) {
				int a = 0;
				int b = 0;
				parse_two_ints(optarg, &a, &b);
				ctx->integration_time_us = (uint32_t)a;
				ctx->range_rate_hz = (uint32_t)b;
				opt->test_case = 51;
				DBG_LOG("input timing(%uus, %uHz)\n", ctx->integration_time_us,
					ctx->range_rate_hz);
			} else {
				opt->test_case = 52;
				DBG_LOG("test case: %d\n", opt->test_case);
			}
			break;
		}
		case 'D': {
			if (optarg) {
				ctx->distance_mode = (uint8_t)atoi(optarg);
				opt->test_case = 53;
				DBG_LOG("set distance mode=%u\n", ctx->distance_mode);
			} else {
				opt->test_case = 54;
				DBG_LOG("test case: %d\n", opt->test_case);
			}
			break;
		}
		case 'O': {
			opt->test_case = 10;
			DBG_LOG("test case: %d\n", opt->test_case);
			break;
		}
		case 'P': {
			if (optarg) {
				ctx->suspend_power = atoi(optarg);
			}
			opt->test_case = 62;
			DBG_LOG("set suspend power=%u\n", ctx->suspend_power);
			break;
		}
		case 'R': {
			if (optarg) {
				parse_threshold(optarg, &ctx->detection_thd);
				opt->test_case = 61;
				DBG_LOG("set threshold: enable=%u, distance_mode=%u, "
					"pk_rate_mode=%u\n",
					ctx->detection_thd.enable, ctx->detection_thd.distance_mode,
					ctx->detection_thd.distance_select,
					ctx->detection_thd.pk_rate_mode,
					ctx->detection_thd.notify_no_target);
				DBG_LOG("                 distance[%u, %u, %u, %u], pk_rate[%.3f, "
					"%.3f]kcps, "
					"snr>%u\n",
					ctx->detection_thd.distance_low_mm,
					ctx->detection_thd.distance_high_mm,
					ctx->detection_thd.pk_rate_low * 1000.f / RATE_SCALE_FACTOR,
					ctx->detection_thd.pk_rate_high * 1000.f /
						RATE_SCALE_FACTOR,
					ctx->detection_thd.snr_threshold);
			} else {
				opt->test_case = 60;
				DBG_LOG("test case: %d\n", opt->test_case);
			}
			break;
		}
		case 's': {
			if (optarg) {
				ctx->debug = atoi(optarg);
				DBG_LOG("debug mode = %d\n", ctx->debug);
			} else {
				print_usage(argv[0]);
				return -1;
			}
			break;
		}
		case 'c': {
			if (optarg) {
				strcpy(ctx->adaptive_xtalk_filename, optarg);
			}
			DBG_LOG("adaptive xtalk file: %s\n", ctx->adaptive_xtalk_filename);
			opt->test_case = 56;
			break;
		}
		case 'C': {
			if (optarg) {
				opt->test_case = 57;
				strcpy(ctx->cal_filename, optarg);
				DBG_LOG("input calibration file: %s\n", ctx->cal_filename);
			} else {
				print_usage(argv[0]);
				return -1;
			}
			break;
		}
		case 'l': {
			int count = sscanf(optarg, "%s %s", ctx->cal_filename, ctx->json_filename);
			if (count != 2) {
				DBG_ERR("invalid arguments\n");
				return -1;
			}
			opt->test_case = 58;
			DBG_LOG("test case: %d [%s => %s]\n", opt->test_case, ctx->cal_filename,
				ctx->json_filename);
			break;
		}
		case 'L': {
			int count = sscanf(optarg, "%s %s", ctx->json_filename, ctx->cal_filename);
			if (count != 2) {
				DBG_ERR("invalid arguments\n");
				return -1;
			}
			opt->test_case = 59;
			DBG_LOG("test case: %d [%s => %s]\n", opt->test_case, ctx->json_filename,
				ctx->cal_filename);
			break;
		}
		case 'M': {
			ctx->max_loop = atoi(optarg);
			DBG_LOG("loop time: %d\n", ctx->max_loop);
			break;
		}
		case 'h':
		default:
			print_usage(argv[0]);
			return -1;
		}
	}

	ctx->use_gpio2 = opt->use_gpio2 ? 1U : 0U;
	return 0;
}

/* -------------------------------------------------------------------------- */
/*  handle SIGINT                                                             */
/* -------------------------------------------------------------------------- */

static void signal_handler(int signum)
{
	if (signum == SIGINT) {
		if (g_ctx.fd_dev >= 0) {
			if (g_ctx.is_ranging) {
				uint32_t ranging = 0;
				ioctl(g_ctx.fd_dev, IOCTL_RANGING, &ranging);
				g_ctx.is_ranging = false;
			}
			vl53lb_reset_config(&g_ctx);
			close(g_ctx.fd_dev);
			g_ctx.fd_dev = -1;
		}
		if (g_ctx.fd_input >= 0) {
			close(g_ctx.fd_input);
			g_ctx.fd_input = -1;
		}
		exit(signum);
	}
}

/* -------------------------------------------------------------------------- */
/*  main                                                                      */
/* -------------------------------------------------------------------------- */

int main(int argc, char **argv)
{
	int rc = 0;
	cmd_options_t opt;

	signal(SIGINT, signal_handler);

	rc = parse_options(argc, argv, &opt, &g_ctx);
	if (rc) {
		return rc;
	}

	rc = vl53lb_open_device(&g_ctx);
	if (rc)
		goto EXIT;

	rc = vl53lb_find_input_event_path(&g_ctx);
	if (rc)
		goto EXIT;

	if (opt.enable_event) {
		rc = vl53lb_open_input(&g_ctx);
		if (rc)
			goto EXIT;
	}

	if (strlen(g_ctx.sysfs_path) > 0) {
		rc = vl53lb_open_debug(&g_ctx);
		if (rc)
			goto EXIT;
	}

	if (g_ctx.debug) {
		rc = vl53lb_set_debug(&g_ctx, g_ctx.debug);
		if (rc)
			goto EXIT;
		if (g_ctx.debug == 1 && opt.test_case != 55)
			mkdir(g_ctx.debug_folder, 0755);
	}

#ifdef MOT_DRV_TOF
	if (opt.has_aim) {
		DBG_LOG("aim distance before execution: %s\n", opt.aim_dist);
	}
#endif //MOT_DRV_TOF

	switch (opt.test_case) {
	case 4:
		rc = example_get_test_version(&g_ctx);
		break;
	case 5:
		rc = example_get_uid(&g_ctx);
		break;
	case 6:
		rc = example_distance_threshold(&g_ctx);
		break;
	case 7:
		rc = example_change_timing_runtime(&g_ctx);
		break;
	case 8:
		rc = example_set_sampling_period(&g_ctx);
		break;
	case 9:
		rc = example_get_params(&g_ctx);
		break;
	case 10:
		rc = example_dump_data(&g_ctx);
		break;
	case 51:
		rc = example_set_timing(&g_ctx);
		break;
	case 52:
		rc = example_get_timing(&g_ctx);
		break;
	case 53:
		rc = example_set_distance_mode(&g_ctx);
		break;
	case 54:
		rc = example_get_distance_mode(&g_ctx);
		break;
	case 55:
		rc = example_xtalk_calibration(&g_ctx);
		break;
	case 56:
		rc = example_get_adaptive_xtalk(&g_ctx);
		break;
	case 57:
		rc = example_set_cali_data(&g_ctx);
		break;
	case 58:
		rc = example_cal_bin2json(&g_ctx);
		break;
	case 59:
		rc = example_cal_json2bin(&g_ctx);
		break;
	case 60:
		rc = example_get_threshold(&g_ctx);
		break;
	case 61:
		rc = example_set_threshold(&g_ctx);
		break;
	case 62:
		rc = example_set_suspend_power(&g_ctx);
		break;
	default:
		print_usage(argv[0]);
		rc = -1;
		break;
	}

#ifdef MOT_DRV_TOF
	if (opt.has_aim) {
		DBG_LOG("aim distance after execution: %s\n", opt.aim_dist);
	}
#endif //MOT_DRV_TOF

EXIT:
	if (g_ctx.debug) {
		vl53lb_set_debug(&g_ctx, 0);
	}
	vl53lb_close_debug(&g_ctx);
	vl53lb_close_device(&g_ctx);
	vl53lb_close_input(&g_ctx);
	return rc;
}