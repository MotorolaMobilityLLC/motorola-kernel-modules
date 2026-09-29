#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <string.h>
#include <unistd.h>
#include <stdio.h>
#include <time.h>

#include "main.h"

static inline int32_t decode_int32(const uint8_t *p_buff)
{

	uint32_t value = ((uint32_t)p_buff[3] << 24U) | ((uint32_t)p_buff[2] << 16U) |
			 ((uint32_t)p_buff[1] << 8U) | (uint32_t)p_buff[0];

	return (int32_t)value;
}

static inline uint32_t decode_uint32(const uint8_t *p_buff)
{
	return ((uint32_t)p_buff[3] << 24) | ((uint32_t)p_buff[2] << 16) |
	       ((uint32_t)p_buff[1] << 8) | ((uint32_t)p_buff[0]);
}

static inline uint16_t decode_uint16(const uint8_t *p_buff)
{
	return ((uint16_t)p_buff[1] << 8) | ((uint16_t)p_buff[0]);
}

static inline void encode_int8(uint8_t *p_buff, int8_t value) { p_buff[0] = (uint8_t)value; }

static inline void encode_uint8(uint8_t *p_buff, uint8_t value) { p_buff[0] = value; }

static inline void encode_uint16(uint8_t *p_buff, uint16_t value)
{
	p_buff[0] = (uint8_t)(value & 0xFFU);
	p_buff[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static inline void encode_uint32(uint8_t *p_buff, uint32_t value)
{
	p_buff[0] = (uint8_t)(value & 0xFFU);
	p_buff[1] = (uint8_t)((value >> 8U) & 0xFFU);
	p_buff[2] = (uint8_t)((value >> 16U) & 0xFFU);
	p_buff[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

uint32_t decode_adaptive_xtalk(uint8_t *pbuff, adaptive_xtalk_t *pstruct)
{
	uint32_t buff_count = 0;
	uint8_t *p_buff = pbuff;

	pstruct->xtalk_monitor_mcps_per_spad = decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_monitor_mcps_per_spad_sigma = decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_monitor_mcps_per_spad_scaled = decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_monitor_location = decode_int32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_monitor_status = decode_int32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_monitor_change_flag = decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_adaptive_mcps_per_spad = decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_adaptive_use_default = decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_applied_mcps_per_spad = decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	pstruct->xtalk_rate_fractional_bits = decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	return buff_count;
}

uint32_t decode_cal_buf(uint8_t *cal_buf, cal_xtalk_rate_t *rate, cal_xtalk_shape *shape)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = cal_buf;
	uint32_t i = 0U;

	rate->mcps_per_spad_max = decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	rate->mcps_per_spad_min = decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	rate->mcps_per_spad_default = decode_uint32(&p_buff[buff_count]);
	buff_count += 4U;

	rate->mcps_frac_bits = (uint8_t)p_buff[buff_count];
	buff_count += 1U;

	rate->silicon_temp_degc = (int8_t)p_buff[buff_count];
	buff_count += 1U;

	for (i = 0U; i < 8U; i++) {
		shape->lut_data[i] = (uint8_t)p_buff[buff_count];
		buff_count += 1U;
	}

	for (i = 0U; i < 2U; i++) {
		shape->leaky_init[i] = decode_uint16(&p_buff[buff_count]);
		buff_count += 2U;
	}

	for (i = 0U; i < 2U; i++) {
		shape->leaky_coeff[i] = (uint8_t)p_buff[buff_count];
		buff_count += 1U;
	}

	shape->lut_size = (uint8_t)p_buff[buff_count];
	buff_count += 1U;

	shape->lut_median_bin = (uint8_t)p_buff[buff_count];
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t encode_xtalk_rate(cal_xtalk_rate_t *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;

	encode_uint32(&p_buff[buff_count], pstruct->mcps_per_spad_max);
	buff_count += 4U;

	encode_uint32(&p_buff[buff_count], pstruct->mcps_per_spad_min);
	buff_count += 4U;

	encode_uint32(&p_buff[buff_count], pstruct->mcps_per_spad_default);
	buff_count += 4U;

	encode_uint8(&p_buff[buff_count], pstruct->mcps_frac_bits);
	buff_count += 1U;

	encode_int8(&p_buff[buff_count], pstruct->silicon_temp_degc);
	buff_count += 1U;

	return buff_count;
}

static inline uint32_t encode_xtalk_shape(cal_xtalk_shape *pstruct, uint8_t *pbuff)
{
	uint32_t buff_count = 0U;
	uint8_t *p_buff = pbuff;
	uint32_t i = 0U;

	for (i = 0U; i < 8; i++) {
		encode_uint8(&p_buff[buff_count], pstruct->lut_data[i]);
		buff_count += 1U;
	}

	for (i = 0U; i < 2; i++) {
		encode_uint16(&p_buff[buff_count], pstruct->leaky_init[i]);
		buff_count += 2U;
	}

	for (i = 0U; i < 2; i++) {
		encode_uint8(&p_buff[buff_count], pstruct->leaky_coeff[i]);
		buff_count += 1U;
	}

	encode_uint8(&p_buff[buff_count], pstruct->lut_size);
	buff_count += 1U;

	encode_uint8(&p_buff[buff_count], pstruct->lut_median_bin);
	buff_count += 1U;

	return buff_count;
}

int vl53lb_write_nvm_cal(vl53lb_ctx_t *ctx)
{
	int rc = 0;
	char nvm_cal_path[128];
	FILE *fp;
	size_t write_count;
	struct vl53lb_nvm_cal_data nvm_cal = { 0 };

	rc = ioctl(ctx->fd_dev, IOCTL_GET_NVM_CAL, &nvm_cal);
	if (rc) {
		DBG_ERR("failed to IOCTL_GET_NVM_CAL : %s\n", strerror(errno));
		return rc;
	}

	snprintf(nvm_cal_path, sizeof(nvm_cal_path), "%s/nvm_cal.bin", ctx->debug_folder);
	fp = fopen(nvm_cal_path, "wb");
	if (!fp) {
		DBG_ERR("failed to open %s for write!\n", nvm_cal_path);
		return -1;
	}
	write_count = fwrite(&nvm_cal, 1, sizeof(nvm_cal), fp);
	if (write_count != sizeof(nvm_cal)) {
		DBG_ERR("failed. write bytes=%zu (expected %zu) for %s\n", write_count,
			sizeof(nvm_cal), nvm_cal_path);
		fclose(fp);
		return -1;
	}
	fclose(fp);

	return 0;
}

int vl53lb_write_config(vl53lb_ctx_t *ctx)
{
	int rc = 0;
	char config_path[128];
	FILE *fp;
	size_t write_count;
	struct vl53lb_config_data config = { 0 };

	rc = ioctl(ctx->fd_dev, IOCTL_GET_CONFIG, &config);
	if (rc) {
		DBG_ERR("failed to IOCTL_GET_CONFIG : %s\n", strerror(errno));
		return rc;
	}

	snprintf(config_path, sizeof(config_path), "%s/config.bin", ctx->debug_folder);
	fp = fopen(config_path, "wb");
	if (!fp) {
		DBG_ERR("failed to open %s for write!\n", config_path);
		return -1;
	}
	write_count = fwrite(&config, 1, sizeof(config), fp);
	if (write_count != sizeof(config)) {
		DBG_ERR("failed. write bytes=%zu (expected %zu) for %s\n", write_count,
			sizeof(config), config_path);
		fclose(fp);
		return -1;
	}
	fclose(fp);

	return 0;
}

int vl53lb_write_adaptive_buf(vl53lb_ctx_t *ctx)
{
	int rc = 0;
	char file_path[128];
	FILE *fp;
	size_t write_count;
	struct vl53lb_adaptive_buf adaptive_buf = { 0 };

	rc = ioctl(ctx->fd_dev, IOCTL_GET_ADAPTIVE_BUF, &adaptive_buf);
	if (rc) {
		DBG_ERR("failed to IOCTL_GET_ADAPTIVE_BUF : %s\n", strerror(errno));
		return rc;
	}

	snprintf(file_path, sizeof(file_path), "%s/adaptive_buf.bin", ctx->debug_folder);
	fp = fopen(file_path, "wb");
	if (!fp) {
		DBG_ERR("failed to open %s for write!\n", file_path);
		return -1;
	}
	write_count = fwrite(&adaptive_buf, 1, sizeof(adaptive_buf), fp);
	if (write_count != sizeof(adaptive_buf)) {
		DBG_ERR("failed. write bytes=%zu (expected %zu) for %s\n", write_count,
			sizeof(adaptive_buf), adaptive_buf);
		fclose(fp);
		return -1;
	}
	fclose(fp);

	return 0;
}

int vl53lb_write_raw_data(vl53lb_ctx_t *ctx)
{
	FILE *fp;
	size_t write_count;
	char raw_data_path[128];
	uint16_t sample_number;
	uint8_t stream_count;
	size_t size;
	int index = 0;

	size = read(ctx->fd_dev, &ctx->raw_data, sizeof(ctx->raw_data));
	if (size < 0) {
		DBG_ERR("failed to read raw data : %s\n", strerror(errno));
		return -1;
	}

	while (size >= sizeof(struct vl53lb_debug_sample)) {
		sample_number = ctx->raw_data[index].sample_number;
		stream_count = ctx->raw_data[index].stream_count;
		snprintf(raw_data_path, sizeof(raw_data_path), "%s/raw_data_%u_%u.bin",
			 ctx->debug_folder, sample_number, stream_count);
		fp = fopen(raw_data_path, "wb");
		if (!fp) {
			DBG_ERR("failed to open %s for write!\n", raw_data_path);
			return -1;
		}
		write_count = fwrite(&ctx->raw_data[index].raw_data, 1,
				     ctx->raw_data[index].raw_size, fp);
		if (write_count != ctx->raw_data[index].raw_size) {
			DBG_ERR("failed. write bytes=%zu (expected %u) for %s\n", write_count,
				ctx->raw_data[index].raw_size, raw_data_path);
			fclose(fp);
			return -1;
		}
		fclose(fp);
		index++;
		size -= sizeof(struct vl53lb_debug_sample);
	}
	return index;
}

uint32_t encode_cal_buf(uint8_t *pbuff, cal_xtalk_rate_t *rate, cal_xtalk_shape *shape)
{
	uint32_t index = 0U;
	index += encode_xtalk_rate(rate, &pbuff[index]);
	index += encode_xtalk_shape(shape, &pbuff[index]);
	return index;
}

int read_input_event(vl53lb_ctx_t *ctx, struct vl53lb_range_data *range_data)
{
	uint32_t time_stamp_sec = 0;
	uint32_t time_stamp_usec = 0;
	static float distance = 0, sigma = 0, sr = 0, amr = 0, near_limit = 0, far_limit = 0;
	static float rate_scale_factor = 0, spad_count = 0;
	struct input_event ev[16];
	int rd, size = sizeof(struct input_event);

	if (ctx->fd_input < 0) {
		DBG_ERR("input fd invalid\n");
		return -1;
	}

	rd = read(ctx->fd_input, ev, size * 16);
	if (rd < 0) {
		DBG_ERR("read error\n");
		return 1;
	} else if (rd % size != 0) {
		DBG_ERR("read unexpected size\n");
		return 1;
	}

	int num_events = rd / size;

	for (int i = 0; i < num_events; i++) {
		if (ev[i].type == EV_ABS) {
			switch (ev[i].code) {
			case ABS_TIMESTAMP_SEC:
				time_stamp_sec = ev[i].value;
				break;
			case ABS_TIMESTAMP_USEC:
				time_stamp_usec = ev[i].value;
				break;
			case ABS_OBJ0_DIST_SIGMA:
				range_data->target[0].distance_mm = ev[i].value >> 16;
				range_data->target[0].range_sigma_mm = ev[i].value & 0xFFFF;
				distance = range_data->target[0].distance_mm / RANGE_SCALE_FACTOR;
				sigma = range_data->target[0].range_sigma_mm / SIGMA_SCALE_FACTOR;
				break;
			case ABS_OBJ0_NEAR_FAR:
				near_limit = (float)(ev[i].value >> 16) / RANGE_SCALE_FACTOR;
				far_limit = (float)(ev[i].value & 0xFFFF) / RANGE_SCALE_FACTOR;
				break;
			case ABS_OBJ0_SIGNAL_RATE:
				range_data->target[0].signal_rate_mcps_per_spad = ev[i].value;
				if (rate_scale_factor > 0) {
					sr = (float)range_data->target[0]
						     .signal_rate_mcps_per_spad /
					     rate_scale_factor;
				}
				break;
			case ABS_AMBIENT_RATE:
				range_data->ambient_rate_mcps_per_spad = ev[i].value;
				if (rate_scale_factor > 0) {
					amr = (float)range_data->ambient_rate_mcps_per_spad /
					      rate_scale_factor;
				}
				break;
			case ABS_SPAD_COUNT_STATUS:
				range_data->spad_count = (ev[i].value >> 16) & 0xFFFF;
				range_data->target[0].range_status = ev[i].value & 0xFF;
				spad_count = (float)range_data->spad_count / SPAD_SCALE_FACTOR;
				break;
			case ABS_XC_SC_OBJ_NUM_ROI:
				range_data->stream_count = (ev[i].value >> 8) & 0xFF;
				range_data->num_obj = (ev[i].value >> 6) & 0x3;
				break;
			case ABS_DMAX_FRAC_BITS:
				range_data->rtn_rate_fractional_bits = ev[i].value & 0xFFFF;
				rate_scale_factor = (1u << range_data->rtn_rate_fractional_bits);
				break;
			case ABS_OBJ1_DIST_SIGMA:
			case ABS_OBJ1_NEAR_FAR:
			case ABS_OBJ1_SIGNAL_RATE:
			case ABS_XTALK_VALUE:
			case ABS_FLUSH:
				/* not used in this demo */
				break;
			default:
				DBG_ERR("unknown EV_ABS, code=0x%x\n", ev[i].code);
				break;
			}
		} else if (ev[i].type == EV_SYN) {
			DBG_LOG("%u.%-6u: Status = %3u, Distance = %6.1f [%6.1f, %6.1f], "
				"Signal = %.3fkcps, Ambient=%.3fkcps, SIGMA=%.3f, Spad=%.3f\n",
				time_stamp_sec, time_stamp_usec, range_data->target[0].range_status,
				distance, near_limit, far_limit, sr * 1000, amr * 1000, sigma,
				spad_count);
		} else {
			DBG_ERR("Unhandled Event type = 0x%X\n", ev[i].type);
		}
	}

	return 0;
}

int vl53lb_sensor_init(vl53lb_ctx_t *ctx)
{
	int rc = ioctl(ctx->fd_dev, IOCTL_SENSOR_INIT, &ctx->use_gpio2);
	if (rc) {
		DBG_ERR("failed to IOCTL_SENSOR_INIT : %s\n", strerror(errno));
		return rc;
	}
	return 0;
}

int vl53lb_get_uid(vl53lb_ctx_t *ctx)
{
	int rc = ioctl(ctx->fd_dev, IOCTL_GET_UID, &ctx->sensor_uid);
	if (rc) {
		DBG_ERR("failed to IOCTL_GET_UID : %s\n", strerror(errno));
		return rc;
	}
	return 0;
}

int vl53lb_get_test_version(vl53lb_ctx_t *ctx)
{
	int rc = ioctl(ctx->fd_dev, IOCTL_GET_TEST_VERSION, &ctx->test_version);
	if (rc) {
		DBG_ERR("failed to IOCTL_GET_TEST_VERSION : %s\n", strerror(errno));
		return rc;
	}
	return 0;
}

int vl53lb_set_suspend_power(vl53lb_ctx_t *ctx)
{
	int rc = ioctl(ctx->fd_dev, IOCTL_SET_SUSPEND_POWER, &ctx->suspend_power);
	if (rc) {
		DBG_ERR("failed to IOCTL_SET_SUSPEND_POWER : %s\n", strerror(errno));
		return rc;
	}
	return 0;
}

int vl53lb_set_xtalk(vl53lb_ctx_t *ctx)
{
	int rc = ioctl(ctx->fd_dev, IOCTL_SET_XTALK, &ctx->xtalk_data);
	if (rc) {
		DBG_ERR("failed to IOCTL_SET_XTALK : %s\n", strerror(errno));
		return rc;
	}
	return 0;
}

int vl53lb_set_param(vl53lb_ctx_t *ctx, struct vl53lb_param *param)
{
	int rc = ioctl(ctx->fd_dev, IOCTL_SET_PARAM, param);
	if (rc) {
		DBG_ERR("failed to IOCTL_SET_PARAM(id=%d) : %s\n", param->id, strerror(errno));
	}
	return rc;
}

int vl53lb_get_param(vl53lb_ctx_t *ctx, struct vl53lb_param *param)
{
	int rc = ioctl(ctx->fd_dev, IOCTL_GET_PARAM, param);
	if (rc) {
		DBG_ERR("failed to IOCTL_GET_PARAM(id=%d) : %s\n", param->id, strerror(errno));
	}
	return rc;
}

int vl53lb_get_enabled(vl53lb_ctx_t *ctx, uint32_t *enabled)
{
	int rc = ioctl(ctx->fd_dev, IOCTL_GET_ENABLED, enabled);
	if (rc) {
		DBG_ERR("failed to IOCTL_GET_ENABLED(enabled=%d) : %s\n", *enabled,
			strerror(errno));
	}
	return rc;
}

int vl53lb_do_flush(vl53lb_ctx_t *ctx)
{
	int rc = ioctl(ctx->fd_dev, IOCTL_FLUSH);
	if (rc) {
		DBG_ERR("failed to IOCTL_FLUSH) : %s\n", strerror(errno));
	}
	return rc;
}

int vl53lb_start_ranging(vl53lb_ctx_t *ctx)
{
	uint32_t ranging = 1;
	int rc = ioctl(ctx->fd_dev, IOCTL_RANGING, &ranging);
	if (rc)
		DBG_ERR("failed to IOCTL_RANGING start : %s\n", strerror(errno));
	else
		ctx->is_ranging = true;
	if (ctx->debug == 1) {
		rc = vl53lb_write_nvm_cal(ctx);
		if (rc) {
			DBG_ERR("failed to write nvm cal data : %d\n", rc);
			return rc;
		}
		rc = vl53lb_write_config(ctx);
		if (rc) {
			DBG_ERR("failed to write config data : %d\n", rc);
			return rc;
		}
		rc = vl53lb_write_adaptive_buf(ctx);
		if (rc) {
			DBG_ERR("failed to write adaptive buffer : %d\n", rc);
			return rc;
		}
	}
	return rc;
}

int vl53lb_stop_ranging(vl53lb_ctx_t *ctx)
{
	uint32_t ranging = 0;
	int rc = ioctl(ctx->fd_dev, IOCTL_RANGING, &ranging);
	if (rc)
		DBG_ERR("failed to IOCTL_RANGING stop : %s\n", strerror(errno));
	else
		ctx->is_ranging = false;
	return rc;
}

int vl53lb_get_result(vl53lb_ctx_t *ctx, struct vl53lb_range_data *range_data)
{
	int rc = ioctl(ctx->fd_dev, IOCTL_GET_RESULT, range_data);
	if (rc) {
		DBG_ERR("failed to IOCTL_GET_RESULT : %s\n", strerror(errno));
	}
	if (ctx->debug == 1) {
		rc = vl53lb_write_raw_data(ctx);
		if (rc < 0) {
			DBG_ERR("failed to write raw data : %d\n", rc);
			return rc;
		}
		rc = 0;
	}
	return rc;
}

int vl53lb_set_delay(vl53lb_ctx_t *ctx, int delay_ms)
{
	int rc = ioctl(ctx->fd_dev, IOCTL_SET_DELAY, &delay_ms);
	if (rc) {
		DBG_ERR("failed to IOCTL_SET_DELAY : %s\n", strerror(errno));
	}
	return rc;
}

int vl53lb_set_debug(vl53lb_ctx_t *ctx, uint8_t debug)
{
	int rc;
	char data[32];
	time_t now = time(NULL);
	struct tm *tm_info = localtime(&now);
	char time_str[32];
	strftime(time_str, sizeof(time_str), "%Y-%m-%d_%H_%M_%S", tm_info);

	snprintf(data, sizeof(data), "%u", debug);
	rc = write(ctx->fd_debug, &data, strlen(data));
	if (rc < 0) {
		DBG_ERR("failed to write debug file : %s\n", strerror(errno));
		return rc;
	}
	DBG_LOG("set debug=%u successfully\n", debug);

	snprintf(ctx->debug_folder, sizeof(ctx->debug_folder), "debug_%s", time_str);
	return 0;
}

int vl53lb_reset_config(vl53lb_ctx_t *ctx)
{
	int rc;
	struct vl53lb_param range_mode;

	/* the default continuous mode */
	range_mode.id = RANGE_MODE;
	range_mode.u.range_mode = 0;
	rc = vl53lb_set_param(ctx, &range_mode);
	if (rc)
		return rc;
	return 0;
}

void print_range_data(const struct vl53lb_range_data *range_data)
{
	float distance, near, far, sigma, signal_rate, snr, reflectance_pc;
	float rate_scale_factor = (1 << range_data->rtn_rate_fractional_bits);
	float amr = (float)range_data->ambient_rate_mcps_per_spad / rate_scale_factor * 1000;
	float spad = (float)range_data->spad_count / SPAD_SCALE_FACTOR;
	float xtalk_value = (float)range_data->xtalk_value / 1000;
	float xtalk_monitor = (float)range_data->xtalk_monitor / 1000;

	DBG_LOG("[%.6f] sc=%4u amr=%.3fkcps spad=%.3f dmax=%u xc=%u, xtk_app=%.3fkcps, "
		"xtk_mon=%.3fkcps, num_obj=%u\n",
		(double)range_data->time_stamp_us / 1000000.0, range_data->stream_count, amr, spad,
		range_data->dmax, range_data->xtalk_change, xtalk_value, xtalk_monitor,
		range_data->num_obj);

	for (int i = 0; i < range_data->num_obj; i++) {
		distance = (float)range_data->target[i].distance_mm / RANGE_SCALE_FACTOR;
		near = (float)range_data->target[i].range_mm_min / RANGE_SCALE_FACTOR;
		far = (float)range_data->target[i].range_mm_max / RANGE_SCALE_FACTOR;
		sigma = (float)range_data->target[i].range_sigma_mm / SIGMA_SCALE_FACTOR;
		signal_rate = (float)range_data->target[i].signal_rate_mcps_per_spad /
			      rate_scale_factor * 1000;
		snr = (float)range_data->target[i].range_snr / SNR_SCALE_FACTOR;
		reflectance_pc =
			(float)range_data->target[i].reflectance_pc / REFLECTANCE_SCALE_FACTOR;
		DBG_LOG("                 %d: status=%4u d=%.3f near=%.3f far=%.3f sigma=%.3f, "
			"sr=%.3fkcps, snr=%.3f, reflectance_pc=%.2f%%\n",
			i, range_data->target[i].range_status, distance, near, far, sigma,
			signal_rate, snr, reflectance_pc);
	}
}