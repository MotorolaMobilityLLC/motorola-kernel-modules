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
	uint32_t xtalk_monitor_mcps_per_spad;
	uint32_t xtalk_monitor_mcps_per_spad_sigma;
	uint32_t xtalk_monitor_mcps_per_spad_scaled;
	int32_t xtalk_monitor_location;
	int32_t xtalk_monitor_status;
	uint32_t xtalk_monitor_change_flag;
	uint32_t xtalk_adaptive_mcps_per_spad;
	uint32_t xtalk_adaptive_use_default;
	uint32_t xtalk_applied_mcps_per_spad;
	uint32_t xtalk_rate_fractional_bits;
} adaptive_xtalk_t;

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

#define RAW_RANGING_MAX_SIZE (0x134FU - 0x1000U + 1U)
typedef struct {
	uint8_t data[RAW_RANGING_MAX_SIZE];
} vl53lb_range_packet_t;

struct vl53lb_debug_sample {
	uint16_t sample_number;
	uint8_t stream_count;
	vl53lb_range_packet_t raw_data;
	uint16_t raw_size;
};

typedef struct {
	int fd_dev;
	int fd_input;
	int fd_debug;
	uint32_t use_gpio2;
	bool xtalk_ready;
	struct vl53lb_xtalk_data xtalk_data;
	char dev_name[32];
	char event_path[128];
	char sysfs_path[128];
	char cal_filename[128];
	char char_filename[128];
	char json_filename[128];
	char debug_folder[128];
	char adaptive_xtalk_filename[128];
	uint32_t range_rate_hz;
	uint32_t integration_time_us;
	uint32_t max_loop;
	uint8_t distance_mode;
	uint8_t cal_mode;
	uint64_t sensor_uid;
	uint32_t test_version;
	uint32_t suspend_power;
	struct vl53lb_detection_thd detection_thd;
	uint8_t debug;
	bool is_ranging;
	struct vl53lb_debug_sample raw_data[128];
} vl53lb_ctx_t;

int example_get_uid(vl53lb_ctx_t *ctx);
int example_get_test_version(vl53lb_ctx_t *ctx);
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
int example_get_adaptive_xtalk(vl53lb_ctx_t *ctx);
int example_set_cali_data(vl53lb_ctx_t *ctx);
int example_cal_bin2json(vl53lb_ctx_t *ctx);
int example_cal_json2bin(vl53lb_ctx_t *ctx);
int example_dump_data(vl53lb_ctx_t *ctx);

int vl53lb_sensor_init(vl53lb_ctx_t *ctx);
int vl53lb_get_uid(vl53lb_ctx_t *ctx);
int vl53lb_get_test_version(vl53lb_ctx_t *ctx);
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
uint32_t decode_adaptive_xtalk(uint8_t *pbuff, adaptive_xtalk_t *pstruct);
uint32_t decode_cal_buf(uint8_t *cal_buf, cal_xtalk_rate_t *rate, cal_xtalk_shape *shape);
uint32_t encode_cal_buf(uint8_t *pbuff, cal_xtalk_rate_t *rate, cal_xtalk_shape *shape);
int vl53lb_set_debug(vl53lb_ctx_t *ctx, uint8_t debug);
int vl53lb_write_config(vl53lb_ctx_t *ctx);
int vl53lb_write_adaptive_buf(vl53lb_ctx_t *ctx);
int vl53lb_write_nvm_cal(vl53lb_ctx_t *ctx);
int vl53lb_write_raw_data(vl53lb_ctx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* MAIN_H_ */