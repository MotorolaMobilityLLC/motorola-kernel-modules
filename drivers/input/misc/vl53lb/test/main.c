/**
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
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

#include "main.h"

/* -------------------------------------------------------------------------- */
/*  Types                                                                     */
/* -------------------------------------------------------------------------- */

typedef struct {
  int dev_num;
  int input_num;
  int test_case;
  bool use_gpio2;
} cmd_options_t;

static vl53lb_ctx_t g_ctx = {
    .fd_dev = -1,
    .fd_input = -1,
    .use_gpio2 = 0,
    .xtalk_ready = false,
    .dev_name = "/dev/vl53lb",
    .input_name = "/dev/input/event",
};

/* -------------------------------------------------------------------------- */
/*  device functions                                            */
/* -------------------------------------------------------------------------- */

static int vl53lb_open_device(vl53lb_ctx_t *ctx)
{
  ctx->fd_dev = open(ctx->dev_name, O_RDWR);
  if (ctx->fd_dev < 0) {
    DBG_ERR("failed to open %s\n", ctx->dev_name);
    return -1;
  }
  DBG_LOG("open %s\n", ctx->dev_name);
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

  ctx->fd_input = open(ctx->input_name, O_RDONLY);
  if (ctx->fd_input < 0) {
    DBG_ERR("failed to open %s\n", ctx->input_name);
    return -1;
  }

  DBG_LOG("open %s\n", ctx->input_name);
  if (ioctl(ctx->fd_input, EVIOCGNAME(sizeof(name)), name) == 0) {
    DBG_LOG("input device name: %s\n", name);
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
  DBG_LOG("  -d <num>                Select VL53LB device instance (e.g. 0 => "
          "/dev/vl53lb0)\n");
  DBG_LOG("  -e <num>                Select input event device (e.g. 0 => "
          "/dev/input/event0)\n");
  DBG_LOG("  -g <0|1>                Enable use of GPIO2 to start/stop ranging (1 = "
          "enable)\n");
  DBG_LOG("\n");
  DBG_LOG("  -t <num>                Select demo / test case:\n");
  DBG_LOG("                            6 : Distance threshold demo       [100, 300]\n");
  DBG_LOG("                            7 : Change timing budget at runtime\n");
  DBG_LOG("                            8 : Set sampling period\n");
  DBG_LOG("                            9 : Read current parameters\n");
  DBG_LOG("\n");
  DBG_LOG("  -T[<time,rate>]         Get / set timing configuration:\n");
  DBG_LOG("                            No argument : get timing (test case 2)\n");
  DBG_LOG("                            time,rate   : set timing (test case 1)\n");
  DBG_LOG("                                         time = integration_time_us\n");
  DBG_LOG("                                         rate = ranging_rate_hz\n");
  DBG_LOG("\n");
  DBG_LOG("  -D[<mode>]              Get / set distance mode:\n");
  DBG_LOG("                            No argument : get distance mode (test case 4)\n");
  DBG_LOG("                            0           : SHORT   (set mode, test case 3)\n");
  DBG_LOG("                            1           : MEDIUM  (set mode, test case 3)\n");
  DBG_LOG("                            2           : LONG    (set mode, test case 3)\n");
  DBG_LOG("\n");
  DBG_LOG("  -X[<mode>]              Xtalk calibration:\n");
  DBG_LOG(
      "                            No argument : run default calibration (mode = 0x7)\n");
  DBG_LOG("                            <mode>      : bitfield: bit0=SHORT, bit1=MEDIUM, "
          "bit2=LONG\n");
  DBG_LOG("                                         (forces test case 5)\n");
  DBG_LOG("\n");
  DBG_LOG("  -M <num>                Number of measurements (loop count)\n");
  DBG_LOG("\n");
  DBG_LOG("Calibration file handling:\n");
  DBG_LOG(
      "  -c <file>               Read calibration from device and write binary file\n");
  DBG_LOG("                           (test case 10)\n");
  DBG_LOG(
      "  -C <file>               Load calibration from binary file and program driver\n");
  DBG_LOG("                           (test case 11)\n");
  DBG_LOG("  -l \"<bin json>\"         Convert calibration binary file to JSON file\n");
  DBG_LOG("                           (test case 12)\n");
  DBG_LOG("  -L \"<json bin>\"         Convert calibration JSON file to binary file\n");
  DBG_LOG("                           (test case 13)\n");
  DBG_LOG("\n");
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
  DBG_LOG("\n");
}

static int parse_two_ints(const char *str, int *a, int *b)
{
  char tmp[64] = {0};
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

static int parse_options(int argc, char **argv, cmd_options_t *opt, vl53lb_ctx_t *ctx)
{
  int option;

  opt->dev_num = -1;
  opt->input_num = -1;
  opt->test_case = 1;
  opt->use_gpio2 = false;
  ctx->range_rate_hz = 30;
  ctx->integration_time_us = 28800;
  ctx->max_loop = 100;
  ctx->distance_mode = 0;
  ctx->cal_mode = 0x7;
  strcpy(ctx->cal_filename, "vl53lb_cal_data.bin");
  strcpy(ctx->char_filename, "vl53lb_cal_char.bin");

  while ((option = getopt(argc, argv, "d:g:e:t:X::C:c:l:L:T::D::M:h")) != -1) {
    switch (option) {
    case 'd': {
      int id = atoi(optarg);
      if (id > 0) {
        opt->dev_num = id;
        snprintf(ctx->dev_name, sizeof(ctx->dev_name), "/dev/vl53lb%d", id);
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
      int id = atoi(optarg);
      if (id > 0) {
        opt->input_num = id;
        snprintf(ctx->input_name, sizeof(ctx->input_name), "/dev/input/event%d", id);
      }
      DBG_LOG("input event: %s\n", ctx->input_name);
      break;
    }
    case 't': {
      opt->test_case = atoi(optarg);
      if (opt->test_case < 6 || opt->test_case > 9) {
        opt->test_case = 1;
      }
      DBG_LOG("test case: %d\n", opt->test_case);
      break;
    }
    case 'X': {
      if (optarg) {
        ctx->cal_mode = (uint8_t)atoi(optarg);
      }
      opt->test_case = 5;
      DBG_LOG("calibration mode: %u\n", ctx->cal_mode);
      break;
    }
    case 'T': {
      if (optarg) {
        int a = 0;
        int b = 0;
        parse_two_ints(optarg, &a, &b);
        ctx->integration_time_us = (uint32_t)a;
        ctx->range_rate_hz = (uint16_t)b;
        opt->test_case = 1;
        DBG_LOG(
            "input timing(%uus, %uHz)\n", ctx->integration_time_us, ctx->range_rate_hz);
      } else {
        opt->test_case = 2;
        DBG_LOG("test case: %d\n", opt->test_case);
      }
      break;
    }
    case 'D': {
      if (optarg) {
        ctx->distance_mode = (uint8_t)atoi(optarg);
        opt->test_case = 3;
        DBG_LOG("set distance mode=%u\n", ctx->distance_mode);
      } else {
        opt->test_case = 4;
        DBG_LOG("test case: %d\n", opt->test_case);
      }
      break;
    }
    case 'c': {
      if (optarg) {
        opt->test_case = 10;
        strcpy(ctx->cal_filename, optarg);
        DBG_LOG("input calibration file: %s\n", ctx->cal_filename);
      } else {
        print_usage(argv[0]);
        return -1;
      }
      break;
    }
    case 'C': {
      if (optarg) {
        opt->test_case = 11;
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
      opt->test_case = 12;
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
      opt->test_case = 13;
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
      uint32_t ranging = 0;
      ioctl(g_ctx.fd_dev, IOCTL_RANGING, &ranging);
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

  if (opt.input_num >= 0) {
    rc = vl53lb_open_input(&g_ctx);
    if (rc)
      goto EXIT;
  }

  rc = vl53lb_sensor_init(&g_ctx);
  if (rc)
    goto EXIT;

  switch (opt.test_case) {
  case 1:
    rc = example_set_timing(&g_ctx);
    break;
  case 2:
    rc = example_get_timing(&g_ctx);
    break;
  case 3:
    rc = example_set_distance_mode(&g_ctx);
    break;
  case 4:
    rc = example_get_distance_mode(&g_ctx);
    break;
  case 5:
    rc = example_xtalk_calibration(&g_ctx);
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
    rc = example_get_cali_data(&g_ctx);
    break;
  case 11:
    rc = example_set_cali_data(&g_ctx);
    break;
  case 12:
    rc = example_cal_bin2json(&g_ctx);
    break;
  case 13:
    rc = example_cal_json2bin(&g_ctx);
    break;
  default:
    print_usage(argv[0]);
    rc = -1;
    break;
  }

EXIT:
  vl53lb_close_device(&g_ctx);
  vl53lb_close_input(&g_ctx);
  return rc;
}