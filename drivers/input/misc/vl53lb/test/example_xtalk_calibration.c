#include <errno.h>
#include <linux/input.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <stdio.h>
#include <time.h>

#include "cJSON.h"
#include "main.h"

#define XTALK_CAL_BUF_SIZE 30U
#define XTALK_CHAR_BUF_SIZE 452U

static void print_xtalk_data(vl53lb_ctx_t *ctx)
{
	cal_xtalk_rate_t rate;
	cal_xtalk_shape shape;
	struct vl53lb_xtalk_data *xtalk_data = &ctx->xtalk_data;

	for (int i = 0; i < 3; i++) {
		if (xtalk_data->is_xtalk[i]) {
			decode_cal_buf(xtalk_data->cal_buf[i], &rate, &shape);
			DBG_LOG("xtalk rate[%d]:%u,%u,%u,%u,%d\n", i, rate.mcps_per_spad_max,
				rate.mcps_per_spad_min, rate.mcps_per_spad_default,
				rate.mcps_frac_bits, rate.silicon_temp_degc);
			DBG_LOG("xtalk shape[%d]:%u,%u,%u,%u,%u,%u,%u,%u\n", i, shape.lut_data[0],
				shape.lut_data[1], shape.lut_data[2], shape.lut_data[3],
				shape.lut_data[4], shape.lut_data[5], shape.lut_data[6],
				shape.lut_data[7]);
			DBG_LOG("            %u,%u,%u,%u,%u,%u\n", shape.leaky_init[0],
				shape.leaky_init[1], shape.leaky_coeff[0], shape.leaky_coeff[1],
				shape.lut_size, shape.lut_median_bin);
		}
	}
}

static int read_xtalk_file(vl53lb_ctx_t *ctx)
{
	FILE *fp;
	size_t read_count;

	fp = fopen(ctx->cal_filename, "rb");
	if (!fp) {
		DBG_ERR("%s is not found\n", ctx->cal_filename);
		return -1;
	}
	read_count = fread(&ctx->xtalk_data, 1, sizeof(ctx->xtalk_data), fp);
	if (read_count != sizeof(ctx->xtalk_data)) {
		DBG_ERR("failed. read bytes=%zu (expected %zu) for %s\n", read_count,
			sizeof(ctx->xtalk_data), ctx->cal_filename);
		fclose(fp);
		return -1;
	}
	fclose(fp);
	return 0;
}

static int write_xtalk_file(const char *path, const uint8_t *buf, size_t size)
{
	FILE *fp;
	size_t write_count;

	if (!buf) {
		DBG_ERR("buffer is NULL for %s\n", path);
		return -1;
	}

	fp = fopen(path, "wb");
	if (!fp) {
		DBG_ERR("failed to open %s for write!\n", path);
		return -1;
	}
	write_count = fwrite(buf, 1, size, fp);
	if (write_count != size) {
		DBG_ERR("failed. write bytes=%zu (expected %zu) for %s\n", write_count, size, path);
		fclose(fp);
		return -1;
	}
	fclose(fp);
	DBG_LOG("write %s successfully!\n", path);
	return 0;
}

int example_xtalk_calibration(vl53lb_ctx_t *ctx)
{
	int rc;
	int loop;
	struct vl53lb_xtalk_cali xtalk_cali = { 0 };
	struct vl53lb_xtalk_data xtalk_data = { 0 };
	uint8_t xtalk_char_buf[3][XTALK_CHAR_BUF_SIZE] = { { 0 } };

	DBG_LOG("Place a 88%% target at 600mm from the sensor and "
		"then press any key to continue\n");

	fflush(stdout);
	getchar();

	rc = vl53lb_sensor_init(ctx);
	if (rc)
		return rc;

	for (loop = 0; loop < 3; loop++) {
		if (((ctx->cal_mode >> loop) & 0x1) == 0)
			continue;
		xtalk_cali.in_distance_mode = loop;
		rc = ioctl(ctx->fd_dev, IOCTL_XTALK_CALI, &xtalk_cali);
		if (rc) {
			DBG_ERR("failed to IOCTL_XTALK_CALI : %s\n", strerror(errno));
			return rc;
		}

		DBG_LOG("xtalk[%d]: value=%f\n", xtalk_cali.in_distance_mode,
			xtalk_cali.out_xtalk_value / 1000.f);

		xtalk_data.is_xtalk[loop] = 1;
		memcpy(xtalk_data.cal_buf[loop], xtalk_cali.out_cal_buf, XTALK_CAL_BUF_SIZE);
		memcpy(xtalk_char_buf[loop], xtalk_cali.out_char_buf, XTALK_CHAR_BUF_SIZE);

		if (ctx->debug == 1) {
			time_t now = time(NULL);
			struct tm *tm_info = localtime(&now);
			char time_str[32];
			strftime(time_str, sizeof(time_str), "%Y-%m-%d_%H_%M_%S", tm_info);
			snprintf(ctx->debug_folder, sizeof(ctx->debug_folder), "debug_cal_%d_%s",
				 loop, time_str);
			mkdir(ctx->debug_folder, 0755);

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
			rc = vl53lb_write_raw_data(ctx);
			if (rc < 0) {
				DBG_ERR("failed to write raw data : %d\n", rc);
				return rc;
			}
		}
	}

	rc = write_xtalk_file(ctx->cal_filename, (const uint8_t *)&xtalk_data, sizeof(xtalk_data));
	if (rc) {
		DBG_ERR("failed to save xtalk calibration file : %d\n", rc);
	}

	rc = write_xtalk_file(ctx->char_filename, xtalk_char_buf[0], XTALK_CHAR_BUF_SIZE * 3);
	if (rc) {
		DBG_ERR("failed to save xtalk characterization file : %d\n", rc);
	}

	return 0;
}

int example_get_adaptive_xtalk(vl53lb_ctx_t *ctx)
{
	int rc = 0;
	FILE *fp;
	char *json_str;
	struct vl53lb_adaptive_buf adaptive_buf = { 0 };
	adaptive_xtalk_t data = { 0 };

	rc = ioctl(ctx->fd_dev, IOCTL_GET_ADAPTIVE_BUF, &adaptive_buf);
	if (rc) {
		DBG_ERR("failed to IOCTL_GET_ADAPTIVE_BUF : %s\n", strerror(errno));
		return rc;
	}
	decode_adaptive_xtalk(&adaptive_buf.data[0], &data);

	cJSON *root = cJSON_CreateObject();
	cJSON *adaptive_xtalk = cJSON_CreateObject();
	if (root == NULL || adaptive_xtalk == NULL) {
		DBG_ERR("failed to create json object\n");
		return -1;
	}
	cJSON_AddStringToObject(root, "device", "vl53lb");
	cJSON_AddItemToObject(root, "adaptive_xtalk", adaptive_xtalk);
	cJSON_AddNumberToObject(adaptive_xtalk, "xtalk_monitor_mcps_per_spad",
				data.xtalk_monitor_mcps_per_spad);
	cJSON_AddNumberToObject(adaptive_xtalk, "xtalk_monitor_mcps_per_spad_sigma",
				data.xtalk_monitor_mcps_per_spad_sigma);
	cJSON_AddNumberToObject(adaptive_xtalk, "xtalk_monitor_mcps_per_spad_scaled",
				data.xtalk_monitor_mcps_per_spad_scaled);
	cJSON_AddNumberToObject(adaptive_xtalk, "xtalk_monitor_location",
				data.xtalk_monitor_location);
	cJSON_AddNumberToObject(adaptive_xtalk, "xtalk_monitor_status", data.xtalk_monitor_status);
	cJSON_AddNumberToObject(adaptive_xtalk, "xtalk_monitor_change_flag",
				data.xtalk_monitor_change_flag);
	cJSON_AddNumberToObject(adaptive_xtalk, "xtalk_adaptive_mcps_per_spad",
				data.xtalk_adaptive_mcps_per_spad);
	cJSON_AddNumberToObject(adaptive_xtalk, "xtalk_adaptive_use_default",
				data.xtalk_adaptive_use_default);
	cJSON_AddNumberToObject(adaptive_xtalk, "xtalk_applied_mcps_per_spad",
				data.xtalk_applied_mcps_per_spad);
	cJSON_AddNumberToObject(adaptive_xtalk, "xtalk_rate_fractional_bits",
				data.xtalk_rate_fractional_bits);
	json_str = cJSON_Print(root);
	fp = fopen(ctx->adaptive_xtalk_filename, "w");
	if (fp) {
		fputs(json_str, fp);
		fclose(fp);
		DBG_LOG("write %s successfully!\n", ctx->adaptive_xtalk_filename);
	} else {
		DBG_ERR("failed to write %s!\n", ctx->adaptive_xtalk_filename);
		return -1;
	}
	cJSON_Delete(root);
	free(json_str);

	return 0;
}

int example_set_cali_data(vl53lb_ctx_t *ctx)
{
	int rc;
	rc = read_xtalk_file(ctx);
	if (rc)
		return rc;

	ctx->xtalk_ready = true;
	print_xtalk_data(ctx);
	rc = vl53lb_set_xtalk(ctx);
	return rc;
}

int example_cal_bin2json(vl53lb_ctx_t *ctx)
{
	int rc;
	int i, j;
	char idx[2];
	cal_xtalk_rate_t rate;
	cal_xtalk_shape shape;
	struct vl53lb_xtalk_data *xtalk_data;
	char *json_str;
	FILE *fp;

	rc = read_xtalk_file(ctx);
	if (rc)
		return rc;

	xtalk_data = &ctx->xtalk_data;

	cJSON *root = cJSON_CreateObject();
	cJSON *cal_select = cJSON_CreateObject();
	if (root == NULL || cal_select == NULL) {
		DBG_ERR("failed to create json object\n");
		return -1;
	}
	cJSON_AddStringToObject(root, "device", "vl53lb");
	cJSON_AddItemToObject(root, "cal_select", cal_select);
	for (i = 0; i < 3; i++) {
		if (xtalk_data->is_xtalk[i]) {
			decode_cal_buf(xtalk_data->cal_buf[i], &rate, &shape);
			snprintf(idx, sizeof(idx), "%d", i);
			cJSON *item = cJSON_CreateObject();
			cJSON_AddItemToObject(cal_select, idx, item);
			// xtalk_rate
			cJSON *xtalk_rate = cJSON_CreateObject();
			cJSON_AddItemToObject(item, "xtalk_rate", xtalk_rate);
			cJSON_AddNumberToObject(xtalk_rate, "mcps_per_spad_max",
						rate.mcps_per_spad_max);
			cJSON_AddNumberToObject(xtalk_rate, "mcps_per_spad_min",
						rate.mcps_per_spad_min);
			cJSON_AddNumberToObject(xtalk_rate, "mcps_per_spad_default",
						rate.mcps_per_spad_default);
			cJSON_AddNumberToObject(xtalk_rate, "mcps_frac_bits", rate.mcps_frac_bits);
			cJSON_AddNumberToObject(xtalk_rate, "silicon_temp_degc",
						rate.silicon_temp_degc);
			// xtalk_shape
			cJSON *xtalk_shape = cJSON_CreateObject();
			cJSON_AddItemToObject(item, "xtalk_shape", xtalk_shape);
			// lut_data
			cJSON *lut_data = cJSON_CreateArray();
			for (j = 0; j < 8; j++) {
				cJSON_AddItemToArray(lut_data,
						     cJSON_CreateNumber((double)shape.lut_data[j]));
			}
			cJSON_AddItemToObject(xtalk_shape, "lut_data", lut_data);
			// leaky_init
			cJSON *leaky_init = cJSON_CreateArray();
			for (j = 0; j < 2; j++) {
				cJSON_AddItemToArray(
					leaky_init,
					cJSON_CreateNumber((double)shape.leaky_init[j]));
			}
			cJSON_AddItemToObject(xtalk_shape, "leaky_init", leaky_init);
			// leaky_coeff
			cJSON *leaky_coeff = cJSON_CreateArray();
			for (j = 0; j < 2; j++) {
				cJSON_AddItemToArray(
					leaky_coeff,
					cJSON_CreateNumber((double)shape.leaky_coeff[j]));
			}
			cJSON_AddItemToObject(xtalk_shape, "leaky_coeff", leaky_coeff);
			cJSON_AddNumberToObject(xtalk_shape, "lut_size", shape.lut_size);
			cJSON_AddNumberToObject(xtalk_shape, "lut_median_bin",
						shape.lut_median_bin);
		}
	}

	json_str = cJSON_Print(root);
	fp = fopen(ctx->json_filename, "w");
	if (fp) {
		fputs(json_str, fp);
		fclose(fp);
		DBG_LOG("write %s successfully!\n", ctx->json_filename);
	} else {
		DBG_ERR("failed to write %s!\n", ctx->json_filename);
		return -1;
	}
	cJSON_Delete(root);
	free(json_str);
	return rc;
}

int example_cal_json2bin(vl53lb_ctx_t *ctx)
{
	int rc;
	int i, j;
	char idx[2];
	struct vl53lb_xtalk_data *xtalk_data = &ctx->xtalk_data;
	cal_xtalk_rate_t rate;
	cal_xtalk_shape shape;

	FILE *fp = fopen(ctx->json_filename, "r");
	if (!fp) {
		DBG_ERR("%s is not found\n", ctx->json_filename);
		return -1;
	}
	fseek(fp, 0, SEEK_END);
	long len = ftell(fp);
	fseek(fp, 0, SEEK_SET);
	char *json_str = (char *)malloc(len + 1);
	fread(json_str, 1, len, fp);
	json_str[len] = '\0';
	fclose(fp);

	cJSON *root = cJSON_Parse(json_str);
	if (!root) {
		DBG_ERR("Failed to parse JSON file %s\n", ctx->json_filename);
		free(json_str);
		return -1;
	}

	cJSON *cal_select = cJSON_GetObjectItem(root, "cal_select");
	if (!cal_select) {
		DBG_ERR("No cal_select in JSON file %s\n", ctx->json_filename);
		cJSON_Delete(root);
		free(json_str);
		return -1;
	}

	for (i = 0; i < 3; i++) {
		snprintf(idx, sizeof(idx), "%d", i);
		cJSON *item = cJSON_GetObjectItem(cal_select, idx);
		if (!item) {
			xtalk_data->is_xtalk[i] = 0;
			continue;
		}

		// xtalk_rate
		cJSON *xtalk_rate = cJSON_GetObjectItem(item, "xtalk_rate");
		rate.mcps_per_spad_max =
			cJSON_GetObjectItem(xtalk_rate, "mcps_per_spad_max")->valuedouble;
		rate.mcps_per_spad_min =
			cJSON_GetObjectItem(xtalk_rate, "mcps_per_spad_min")->valuedouble;
		rate.mcps_per_spad_default =
			cJSON_GetObjectItem(xtalk_rate, "mcps_per_spad_default")->valuedouble;
		rate.mcps_frac_bits =
			cJSON_GetObjectItem(xtalk_rate, "mcps_frac_bits")->valuedouble;
		rate.silicon_temp_degc =
			cJSON_GetObjectItem(xtalk_rate, "silicon_temp_degc")->valuedouble;

		// xtalk_shape
		cJSON *xtalk_shape = cJSON_GetObjectItem(item, "xtalk_shape");

		// lut_data
		cJSON *lut_data = cJSON_GetObjectItem(xtalk_shape, "lut_data");
		for (j = 0; j < 8; j++) {
			cJSON *val = cJSON_GetArrayItem(lut_data, j);
			shape.lut_data[j] = val ? val->valuedouble : 0;
		}
		// leaky_init
		cJSON *leaky_init = cJSON_GetObjectItem(xtalk_shape, "leaky_init");
		for (j = 0; j < 2; j++) {
			cJSON *val = cJSON_GetArrayItem(leaky_init, j);
			shape.leaky_init[j] = val ? val->valuedouble : 0;
		}
		// leaky_coeff
		cJSON *leaky_coeff = cJSON_GetObjectItem(xtalk_shape, "leaky_coeff");
		for (j = 0; j < 2; j++) {
			cJSON *val = cJSON_GetArrayItem(leaky_coeff, j);
			shape.leaky_coeff[j] = val ? val->valuedouble : 0;
		}
		shape.lut_size = cJSON_GetObjectItem(xtalk_shape, "lut_size")->valueint;
		shape.lut_median_bin = cJSON_GetObjectItem(xtalk_shape, "lut_median_bin")->valueint;

		encode_cal_buf(&xtalk_data->cal_buf[i][0], &rate, &shape);
		xtalk_data->is_xtalk[i] = 1;
	}
	cJSON_Delete(root);
	free(json_str);

	rc = write_xtalk_file(ctx->cal_filename, (const uint8_t *)xtalk_data, sizeof(*xtalk_data));
	if (rc) {
		DBG_ERR("failed to save xtalk calibration file : %d\n", rc);
	}
	return rc;
}