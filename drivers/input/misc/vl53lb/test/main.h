#ifndef MAIN_H_
#define MAIN_H_

#include <linux/types.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

#include "vl53lb.h"

#ifdef __ANDROID__
#include <android/log.h>
#define DBG_LOG(fmt, ...) LOGI("vl53lb", fmt, ##__VA_ARGS__)
#define DBG_ERR(fmt, ...) LOGE("vl53lb", fmt, ##__VA_ARGS__)
#else
#define DBG_LOG(fmt, ...) printf(fmt, ##__VA_ARGS__)
#define DBG_ERR(fmt, ...) printf(fmt, ##__VA_ARGS__)
#endif

typedef struct {
	uint32_t mcps_per_spad_max;
	uint32_t mcps_per_spad_min;
	uint32_t mcps_per_spad_default;
	uint8_t mcps_frac_bits;
	int8_t silicon_temp_degc;
} cal_xtalk_rate_t;

typedef struct {
	uint8_t lut_data[8];
	uint16_t leaky_init[2];
	uint8_t leaky_coeff[2];
	uint8_t lut_size;
	uint8_t lut_median_bin;
} cal_xtalk_shape;

typedef struct {
	int fd_dev;
	int fd_input;
	uint32_t use_gpio2;
	bool xtalk_ready;
	struct vl53lb_xtalk_data xtalk_data;
	char dev_name[32];
	char input_name[32];
	char cal_filename[128];
	char char_filename[128];
	char json_filename[128];
	uint16_t range_rate_hz;
	uint32_t integration_time_us;
	uint32_t max_loop;
	uint8_t distance_mode;
	uint8_t cal_mode;
	uint64_t sensor_uid;
	uint32_t suspend_power;
	struct vl53lb_detection_thd detection_thd;
} vl53lb_ctx_t;

int example_get_uid(vl53lb_ctx_t *ctx);
int example_set_suspend_power(vl53lb_ctx_t *ctx);
int example_set_timing(vl53lb_ctx_t *ctx);
int example_get_timing(vl53lb_ctx_t *ctx);
int example_set_distance_mode(vl53lb_ctx_t *ctx);
int example_get_distance_mode(vl53lb_ctx_t *ctx);
int example_set_threshold(vl53lb_ctx_t *ctx);
int example_get_threshold(vl53lb_ctx_t *ctx);
int example_distance_threshold(vl53lb_ctx_t *ctx);
int example_change_timing_runtime(vl53lb_ctx_t *ctx);
int example_set_sampling_period(vl53lb_ctx_t *ctx);
int example_get_params(vl53lb_ctx_t *ctx);
int example_xtalk_calibration(vl53lb_ctx_t *ctx);
int example_get_cali_data(vl53lb_ctx_t *ctx);
int example_set_cali_data(vl53lb_ctx_t *ctx);
int example_cal_bin2json(vl53lb_ctx_t *ctx);
int example_cal_json2bin(vl53lb_ctx_t *ctx);

int vl53lb_sensor_init(vl53lb_ctx_t *ctx);
int vl53lb_get_uid(vl53lb_ctx_t *ctx);
int vl53lb_set_suspend_power(vl53lb_ctx_t *ctx);
int vl53lb_set_xtalk(vl53lb_ctx_t *ctx);
int read_input_event(vl53lb_ctx_t *ctx, struct vl53lb_range_data *range_data);
int vl53lb_set_param(vl53lb_ctx_t *ctx, struct vl53lb_param *param);
int vl53lb_get_param(vl53lb_ctx_t *ctx, struct vl53lb_param *param);
int vl53lb_get_enabled(vl53lb_ctx_t *ctx, uint32_t *enabled);
int vl53lb_do_flush(vl53lb_ctx_t *ctx);
int vl53lb_start_ranging(vl53lb_ctx_t *ctx);
int vl53lb_stop_ranging(vl53lb_ctx_t *ctx);
int vl53lb_get_result(vl53lb_ctx_t *ctx, struct vl53lb_range_data *range_data);
int vl53lb_set_delay(vl53lb_ctx_t *ctx, int delay_ms);
int vl53lb_reset_config(vl53lb_ctx_t *ctx);
void print_range_data(const struct vl53lb_range_data *range_data);
uint32_t decode_cal_buf(uint8_t *cal_buf, cal_xtalk_rate_t *rate, cal_xtalk_shape *shape);
uint32_t encode_cal_buf(uint8_t *pbuff, cal_xtalk_rate_t *rate, cal_xtalk_shape *shape);

#ifdef __cplusplus
}
#endif

#endif /* MAIN_H_ */