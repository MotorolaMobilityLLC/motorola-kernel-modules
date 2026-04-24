/*******************************************************************************
* @file    vl53lb_hip_corr1_shapes.c
* @author  IMG Software Team
* @brief   VL53LB Host Algo Processing
********************************************************************************
* @attention
*
* Copyright (c) 2026 STMicroelectronics
* All rights reserved.
*
* This software is licensed under terms that can be found in the LICENSE file
* in the root directory of this software component.
*
*******************************************************************************/

#include "vl53lb_hap_platform_log.h"

#include "vl53lb_hap_common_defs.h"
#include "vl53lb_hap_common_luts.h"
#include "vl53lb_hip_corr1_shapes.h"

void vl53lb_hip_corr1_shape_short(
	int32_t                         filter_latency,
	struct  vl53lb_hip_corr1_hist  *pdata)
{

	int32_t o = filter_latency;

	memset(pdata, 0U, sizeof(struct vl53lb_hip_corr1_hist));
	pdata->no_of_bins = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;

	pdata->data[o + 4] = 65U;
	pdata->data[o + 5] = 1896U;
	pdata->data[o + 6] = 9068U;
	pdata->data[o + 7] = 14793U;
	pdata->data[o + 8] = 16384U;
	pdata->data[o + 9] = 12875U;
	pdata->data[o + 10] = 7455U;
	pdata->data[o + 11] = 4231U;
	pdata->data[o + 12] = 2580U;
	pdata->data[o + 13] = 1616U;
	pdata->data[o + 14] = 1023U;
	pdata->data[o + 15] = 655U;
	pdata->data[o + 16] = 426U;
	pdata->data[o + 17] = 283U;
	pdata->data[o + 18] = 192U;
	pdata->data[o + 19] = 132U;
	pdata->data[o + 20] = 93U;
	pdata->data[o + 21] = 66U;
	pdata->data[o + 22] = 48U;
	pdata->data[o + 23] = 36U;
	pdata->data[o + 24] = 27U;
	pdata->data[o + 25] = 22U;
	pdata->data[o + 26] = 18U;
	pdata->data[o + 27] = 16U;
	pdata->data[o + 28] = 14U;
	pdata->data[o + 29] = 13U;
	pdata->data[o + 30] = 12U;
	pdata->data[o + 31] = 11U;
	pdata->data[o + 32] = 11U;
	pdata->data[o + 33] = 11U;
	pdata->data[o + 34] = 11U;
	pdata->data[o + 35] = 11U;
	pdata->data[o + 36] = 11U;
	pdata->data[o + 37] = 11U;
	pdata->data[o + 38] = 11U;
	pdata->data[o + 39] = 11U;
	pdata->data[o + 40] = 11U;
	pdata->data[o + 41] = 11U;
	pdata->data[o + 42] = 11U;
	pdata->data[o + 43] = 10U;
	pdata->data[o + 44] = 10U;
	pdata->data[o + 45] = 10U;
	pdata->data[o + 46] = 10U;
	pdata->data[o + 47] = 10U;
	pdata->data[o + 48] = 10U;
	pdata->data[o + 49] = 10U;
	pdata->data[o + 50] = 10U;
	pdata->data[o + 51] = 10U;
	pdata->data[o + 52] = 9U;
	pdata->data[o + 53] = 9U;
	pdata->data[o + 54] = 9U;
	pdata->data[o + 55] = 9U;
	pdata->data[o + 56] = 9U;
	pdata->data[o + 57] = 9U;
	pdata->data[o + 58] = 9U;
	pdata->data[o + 59] = 9U;
	pdata->data[o + 60] = 9U;
	pdata->data[o + 61] = 9U;
	pdata->data[o + 62] = 8U;
	pdata->data[o + 63] = 8U;
	pdata->data[o + 64] = 8U;
	pdata->data[o + 65] = 8U;
	pdata->data[o + 66] = 8U;
	pdata->data[o + 67] = 8U;
	pdata->data[o + 68] = 8U;
	pdata->data[o + 69] = 8U;
	pdata->data[o + 70] = 8U;
	pdata->data[o + 71] = 8U;
	pdata->data[o + 72] = 8U;
	pdata->data[o + 73] = 8U;
	pdata->data[o + 74] = 8U;
	pdata->data[o + 75] = 7U;
	pdata->data[o + 76] = 7U;
	pdata->data[o + 77] = 7U;
	pdata->data[o + 78] = 7U;
	pdata->data[o + 79] = 7U;
	pdata->data[o + 80] = 7U;
	pdata->data[o + 81] = 7U;
	pdata->data[o + 82] = 7U;
	pdata->data[o + 83] = 7U;
	pdata->data[o + 84] = 7U;
	pdata->data[o + 85] = 7U;
	pdata->data[o + 86] = 7U;
	pdata->data[o + 87] = 7U;
	pdata->data[o + 88] = 7U;
	pdata->data[o + 89] = 7U;
	pdata->data[o + 90] = 7U;
	pdata->data[o + 91] = 6U;
	pdata->data[o + 92] = 6U;
	pdata->data[o + 93] = 6U;
	pdata->data[o + 94] = 6U;
	pdata->data[o + 95] = 6U;
	pdata->data[o + 96] = 6U;
	pdata->data[o + 97] = 6U;
	pdata->data[o + 98] = 6U;
	pdata->data[o + 99] = 6U;
	pdata->data[o + 100] = 6U;
	pdata->data[o + 101] = 6U;
	pdata->data[o + 102] = 6U;
	pdata->data[o + 103] = 6U;
	pdata->data[o + 104] = 6U;
	pdata->data[o + 105] = 6U;
	pdata->data[o + 106] = 6U;
	pdata->data[o + 107] = 6U;
	pdata->data[o + 108] = 6U;
	pdata->data[o + 109] = 6U;
	pdata->data[o + 110] = 5U;
	pdata->data[o + 111] = 5U;
	pdata->data[o + 112] = 5U;
	pdata->data[o + 113] = 5U;
	pdata->data[o + 114] = 5U;
	pdata->data[o + 115] = 5U;
	pdata->data[o + 116] = 5U;
	pdata->data[o + 117] = 5U;
	pdata->data[o + 118] = 5U;
	pdata->data[o + 119] = 5U;
	pdata->data[o + 120] = 5U;
	pdata->data[o + 121] = 5U;
	pdata->data[o + 122] = 5U;
	pdata->data[o + 123] = 5U;
	pdata->data[o + 124] = 5U;
	pdata->data[o + 125] = 5U;
	pdata->data[o + 126] = 5U;
	pdata->data[o + 127] = 5U;
}

void vl53lb_hip_corr1_shape_medium(
	int32_t                         filter_latency,
	struct  vl53lb_hip_corr1_hist  *pdata)
{

	int32_t o = filter_latency;

	memset(pdata, 0U, sizeof(struct vl53lb_hip_corr1_hist));
	pdata->no_of_bins = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;

	pdata->data[o + 4] = 16U;
	pdata->data[o + 5] = 1294U;
	pdata->data[o + 6] = 8170U;
	pdata->data[o + 7] = 14289U;
	pdata->data[o + 8] = 16384U;
	pdata->data[o + 9] = 13909U;
	pdata->data[o + 10] = 6685U;
	pdata->data[o + 11] = 2436U;
	pdata->data[o + 12] = 968U;
	pdata->data[o + 13] = 412U;
	pdata->data[o + 14] = 191U;
	pdata->data[o + 15] = 95U;
	pdata->data[o + 16] = 51U;
	pdata->data[o + 17] = 29U;
	pdata->data[o + 18] = 19U;
	pdata->data[o + 19] = 14U;
	pdata->data[o + 20] = 13U;
	pdata->data[o + 21] = 13U;
	pdata->data[o + 22] = 13U;
	pdata->data[o + 23] = 12U;
	pdata->data[o + 24] = 11U;
	pdata->data[o + 25] = 11U;
	pdata->data[o + 26] = 10U;
	pdata->data[o + 27] = 10U;
	pdata->data[o + 28] = 10U;
	pdata->data[o + 29] = 9U;
	pdata->data[o + 30] = 9U;
	pdata->data[o + 31] = 9U;
	pdata->data[o + 32] = 9U;
	pdata->data[o + 33] = 8U;
	pdata->data[o + 34] = 8U;
	pdata->data[o + 35] = 8U;
	pdata->data[o + 36] = 8U;
	pdata->data[o + 37] = 8U;
	pdata->data[o + 38] = 8U;
	pdata->data[o + 39] = 7U;
	pdata->data[o + 40] = 7U;
	pdata->data[o + 41] = 7U;
	pdata->data[o + 42] = 7U;
	pdata->data[o + 43] = 7U;
	pdata->data[o + 44] = 7U;
	pdata->data[o + 45] = 7U;
	pdata->data[o + 46] = 7U;
	pdata->data[o + 47] = 6U;
	pdata->data[o + 48] = 6U;
	pdata->data[o + 49] = 6U;
	pdata->data[o + 50] = 6U;
	pdata->data[o + 51] = 6U;
	pdata->data[o + 52] = 6U;
	pdata->data[o + 53] = 6U;
	pdata->data[o + 54] = 6U;
	pdata->data[o + 55] = 6U;
	pdata->data[o + 56] = 6U;
	pdata->data[o + 57] = 6U;
	pdata->data[o + 58] = 6U;
	pdata->data[o + 59] = 5U;
	pdata->data[o + 60] = 5U;
	pdata->data[o + 61] = 5U;
	pdata->data[o + 62] = 5U;
	pdata->data[o + 63] = 5U;
	pdata->data[o + 64] = 5U;
	pdata->data[o + 65] = 5U;
	pdata->data[o + 66] = 5U;
	pdata->data[o + 67] = 5U;
	pdata->data[o + 68] = 5U;
	pdata->data[o + 69] = 5U;
	pdata->data[o + 70] = 5U;
	pdata->data[o + 71] = 5U;
	pdata->data[o + 72] = 5U;
	pdata->data[o + 73] = 5U;
	pdata->data[o + 74] = 5U;
	pdata->data[o + 75] = 5U;
	pdata->data[o + 76] = 5U;
	pdata->data[o + 77] = 5U;
	pdata->data[o + 78] = 5U;
	pdata->data[o + 79] = 5U;
	pdata->data[o + 80] = 5U;
	pdata->data[o + 81] = 5U;
	pdata->data[o + 82] = 5U;
	pdata->data[o + 83] = 5U;
	pdata->data[o + 84] = 5U;
	pdata->data[o + 85] = 5U;
	pdata->data[o + 86] = 5U;
	pdata->data[o + 87] = 5U;
	pdata->data[o + 88] = 5U;
	pdata->data[o + 89] = 5U;
	pdata->data[o + 90] = 5U;
	pdata->data[o + 91] = 5U;
	pdata->data[o + 92] = 5U;
	pdata->data[o + 93] = 5U;
	pdata->data[o + 94] = 5U;
	pdata->data[o + 95] = 5U;
	pdata->data[o + 96] = 5U;
	pdata->data[o + 97] = 5U;
	pdata->data[o + 98] = 5U;
	pdata->data[o + 99] = 5U;
	pdata->data[o + 100] = 5U;
	pdata->data[o + 101] = 5U;
	pdata->data[o + 102] = 5U;
	pdata->data[o + 103] = 5U;
	pdata->data[o + 104] = 5U;
	pdata->data[o + 105] = 5U;
	pdata->data[o + 106] = 5U;
	pdata->data[o + 107] = 5U;
	pdata->data[o + 108] = 5U;
	pdata->data[o + 109] = 5U;
	pdata->data[o + 110] = 5U;
	pdata->data[o + 111] = 5U;
	pdata->data[o + 112] = 5U;
	pdata->data[o + 113] = 4U;
	pdata->data[o + 114] = 4U;
	pdata->data[o + 115] = 4U;
	pdata->data[o + 116] = 4U;
	pdata->data[o + 117] = 4U;
	pdata->data[o + 118] = 4U;
	pdata->data[o + 119] = 4U;
	pdata->data[o + 120] = 4U;
	pdata->data[o + 121] = 4U;
	pdata->data[o + 122] = 4U;
	pdata->data[o + 123] = 4U;
	pdata->data[o + 124] = 4U;
	pdata->data[o + 125] = 4U;
	pdata->data[o + 126] = 4U;
	pdata->data[o + 127] = 4U;
}

void vl53lb_hip_corr1_shape_long(
	int32_t                         filter_latency,
	struct  vl53lb_hip_corr1_hist  *pdata)
{

	int32_t o = filter_latency;

	memset(pdata, 0U, sizeof(struct vl53lb_hip_corr1_hist));
	pdata->no_of_bins = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;

	pdata->data[o + 2] = 7U;
	pdata->data[o + 3] = 18U;
	pdata->data[o + 4] = 31U;
	pdata->data[o + 5] = 1028U;
	pdata->data[o + 6] = 7892U;
	pdata->data[o + 7] = 14856U;
	pdata->data[o + 8] = 16384U;
	pdata->data[o + 9] = 14813U;
	pdata->data[o + 10] = 7199U;
	pdata->data[o + 11] = 1512U;
	pdata->data[o + 12] = 282U;
	pdata->data[o + 13] = 75U;
	pdata->data[o + 14] = 33U;
	pdata->data[o + 15] = 24U;
	pdata->data[o + 16] = 21U;
	pdata->data[o + 17] = 19U;
	pdata->data[o + 18] = 18U;
	pdata->data[o + 19] = 16U;
	pdata->data[o + 20] = 16U;
	pdata->data[o + 21] = 15U;
	pdata->data[o + 22] = 14U;
	pdata->data[o + 23] = 13U;
	pdata->data[o + 24] = 13U;
	pdata->data[o + 25] = 12U;
	pdata->data[o + 26] = 12U;
	pdata->data[o + 27] = 11U;
	pdata->data[o + 28] = 11U;
	pdata->data[o + 29] = 11U;
	pdata->data[o + 30] = 10U;
	pdata->data[o + 31] = 10U;
	pdata->data[o + 32] = 10U;
	pdata->data[o + 33] = 9U;
	pdata->data[o + 34] = 9U;
	pdata->data[o + 35] = 9U;
	pdata->data[o + 36] = 8U;
	pdata->data[o + 37] = 8U;
	pdata->data[o + 38] = 8U;
	pdata->data[o + 39] = 8U;
	pdata->data[o + 40] = 8U;
	pdata->data[o + 41] = 8U;
	pdata->data[o + 42] = 7U;
	pdata->data[o + 43] = 7U;
	pdata->data[o + 44] = 7U;
	pdata->data[o + 45] = 7U;
	pdata->data[o + 46] = 7U;
	pdata->data[o + 47] = 7U;
	pdata->data[o + 48] = 7U;
	pdata->data[o + 49] = 7U;
	pdata->data[o + 50] = 7U;
	pdata->data[o + 51] = 7U;
	pdata->data[o + 52] = 7U;
	pdata->data[o + 53] = 7U;
	pdata->data[o + 54] = 7U;
	pdata->data[o + 55] = 7U;
	pdata->data[o + 56] = 7U;
	pdata->data[o + 57] = 7U;
	pdata->data[o + 58] = 7U;
	pdata->data[o + 59] = 7U;
	pdata->data[o + 60] = 7U;
	pdata->data[o + 61] = 7U;
	pdata->data[o + 62] = 7U;
	pdata->data[o + 63] = 7U;
	pdata->data[o + 64] = 7U;
	pdata->data[o + 65] = 7U;
	pdata->data[o + 66] = 7U;
	pdata->data[o + 67] = 7U;
	pdata->data[o + 68] = 7U;
	pdata->data[o + 69] = 7U;
	pdata->data[o + 70] = 7U;
	pdata->data[o + 71] = 7U;
	pdata->data[o + 72] = 7U;
	pdata->data[o + 73] = 7U;
	pdata->data[o + 74] = 7U;
	pdata->data[o + 75] = 7U;
	pdata->data[o + 76] = 7U;
	pdata->data[o + 77] = 7U;
	pdata->data[o + 78] = 7U;
	pdata->data[o + 79] = 7U;
	pdata->data[o + 80] = 7U;
	pdata->data[o + 81] = 7U;
	pdata->data[o + 82] = 7U;
	pdata->data[o + 83] = 7U;
	pdata->data[o + 84] = 7U;
	pdata->data[o + 85] = 7U;
	pdata->data[o + 86] = 6U;
	pdata->data[o + 87] = 6U;
	pdata->data[o + 88] = 6U;
	pdata->data[o + 89] = 6U;
	pdata->data[o + 90] = 6U;
	pdata->data[o + 91] = 6U;
	pdata->data[o + 92] = 6U;
	pdata->data[o + 93] = 6U;
	pdata->data[o + 94] = 6U;
	pdata->data[o + 95] = 6U;
	pdata->data[o + 96] = 6U;
	pdata->data[o + 97] = 6U;
	pdata->data[o + 98] = 6U;
	pdata->data[o + 99] = 6U;
	pdata->data[o + 100] = 6U;
	pdata->data[o + 101] = 6U;
	pdata->data[o + 102] = 6U;
	pdata->data[o + 103] = 6U;
	pdata->data[o + 104] = 6U;
	pdata->data[o + 105] = 6U;
	pdata->data[o + 106] = 6U;
	pdata->data[o + 107] = 6U;
	pdata->data[o + 108] = 6U;
	pdata->data[o + 109] = 6U;
	pdata->data[o + 110] = 6U;
	pdata->data[o + 111] = 6U;
	pdata->data[o + 112] = 6U;
	pdata->data[o + 113] = 6U;
	pdata->data[o + 114] = 6U;
	pdata->data[o + 115] = 6U;
	pdata->data[o + 116] = 6U;
	pdata->data[o + 117] = 6U;
	pdata->data[o + 118] = 6U;
	pdata->data[o + 119] = 6U;
	pdata->data[o + 120] = 6U;
	pdata->data[o + 121] = 6U;
	pdata->data[o + 122] = 6U;
	pdata->data[o + 123] = 6U;
	pdata->data[o + 124] = 6U;
	pdata->data[o + 125] = 6U;
	pdata->data[o + 126] = 6U;
	pdata->data[o + 127] = 6U;
}

void vl53lb_hip_corr1_shape_extended(
	int32_t                         filter_latency,
	struct  vl53lb_hip_corr1_hist  *pdata)
{

	int32_t o = filter_latency;

	memset(pdata, 0U, sizeof(struct vl53lb_hip_corr1_hist));
	pdata->no_of_bins = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;

	pdata->data[o + 2] = 7U;
	pdata->data[o + 3] = 18U;
	pdata->data[o + 4] = 31U;
	pdata->data[o + 5] = 1028U;
	pdata->data[o + 6] = 7892U;
	pdata->data[o + 7] = 14856U;
	pdata->data[o + 8] = 16384U;
	pdata->data[o + 9] = 14813U;
	pdata->data[o + 10] = 7199U;
	pdata->data[o + 11] = 1512U;
	pdata->data[o + 12] = 282U;
	pdata->data[o + 13] = 75U;
	pdata->data[o + 14] = 33U;
	pdata->data[o + 15] = 24U;
	pdata->data[o + 16] = 21U;
	pdata->data[o + 17] = 19U;
	pdata->data[o + 18] = 18U;
	pdata->data[o + 19] = 16U;
	pdata->data[o + 20] = 16U;
	pdata->data[o + 21] = 15U;
	pdata->data[o + 22] = 14U;
	pdata->data[o + 23] = 13U;
	pdata->data[o + 24] = 13U;
	pdata->data[o + 25] = 12U;
	pdata->data[o + 26] = 12U;
	pdata->data[o + 27] = 11U;
	pdata->data[o + 28] = 11U;
	pdata->data[o + 29] = 11U;
	pdata->data[o + 30] = 10U;
	pdata->data[o + 31] = 10U;
	pdata->data[o + 32] = 10U;
	pdata->data[o + 33] = 9U;
	pdata->data[o + 34] = 9U;
	pdata->data[o + 35] = 9U;
	pdata->data[o + 36] = 8U;
	pdata->data[o + 37] = 8U;
	pdata->data[o + 38] = 8U;
	pdata->data[o + 39] = 8U;
	pdata->data[o + 40] = 8U;
	pdata->data[o + 41] = 8U;
	pdata->data[o + 42] = 7U;
	pdata->data[o + 43] = 7U;
	pdata->data[o + 44] = 7U;
	pdata->data[o + 45] = 7U;
	pdata->data[o + 46] = 7U;
	pdata->data[o + 47] = 7U;
	pdata->data[o + 48] = 7U;
	pdata->data[o + 49] = 7U;
	pdata->data[o + 50] = 7U;
	pdata->data[o + 51] = 7U;
	pdata->data[o + 52] = 7U;
	pdata->data[o + 53] = 7U;
	pdata->data[o + 54] = 7U;
	pdata->data[o + 55] = 7U;
	pdata->data[o + 56] = 7U;
	pdata->data[o + 57] = 7U;
	pdata->data[o + 58] = 7U;
	pdata->data[o + 59] = 7U;
	pdata->data[o + 60] = 7U;
	pdata->data[o + 61] = 7U;
	pdata->data[o + 62] = 7U;
	pdata->data[o + 63] = 7U;
	pdata->data[o + 64] = 7U;
	pdata->data[o + 65] = 7U;
	pdata->data[o + 66] = 7U;
	pdata->data[o + 67] = 7U;
	pdata->data[o + 68] = 7U;
	pdata->data[o + 69] = 7U;
	pdata->data[o + 70] = 7U;
	pdata->data[o + 71] = 7U;
	pdata->data[o + 72] = 7U;
	pdata->data[o + 73] = 7U;
	pdata->data[o + 74] = 7U;
	pdata->data[o + 75] = 7U;
	pdata->data[o + 76] = 7U;
	pdata->data[o + 77] = 7U;
	pdata->data[o + 78] = 7U;
	pdata->data[o + 79] = 7U;
	pdata->data[o + 80] = 7U;
	pdata->data[o + 81] = 7U;
	pdata->data[o + 82] = 7U;
	pdata->data[o + 83] = 7U;
	pdata->data[o + 84] = 7U;
	pdata->data[o + 85] = 7U;
	pdata->data[o + 86] = 6U;
	pdata->data[o + 87] = 6U;
	pdata->data[o + 88] = 6U;
	pdata->data[o + 89] = 6U;
	pdata->data[o + 90] = 6U;
	pdata->data[o + 91] = 6U;
	pdata->data[o + 92] = 6U;
	pdata->data[o + 93] = 6U;
	pdata->data[o + 94] = 6U;
	pdata->data[o + 95] = 6U;
	pdata->data[o + 96] = 6U;
	pdata->data[o + 97] = 6U;
	pdata->data[o + 98] = 6U;
	pdata->data[o + 99] = 6U;
	pdata->data[o + 100] = 6U;
	pdata->data[o + 101] = 6U;
	pdata->data[o + 102] = 6U;
	pdata->data[o + 103] = 6U;
	pdata->data[o + 104] = 6U;
	pdata->data[o + 105] = 6U;
	pdata->data[o + 106] = 6U;
	pdata->data[o + 107] = 6U;
	pdata->data[o + 108] = 6U;
	pdata->data[o + 109] = 6U;
	pdata->data[o + 110] = 6U;
	pdata->data[o + 111] = 6U;
	pdata->data[o + 112] = 6U;
	pdata->data[o + 113] = 6U;
	pdata->data[o + 114] = 6U;
	pdata->data[o + 115] = 6U;
	pdata->data[o + 116] = 6U;
	pdata->data[o + 117] = 6U;
	pdata->data[o + 118] = 6U;
	pdata->data[o + 119] = 6U;
	pdata->data[o + 120] = 6U;
	pdata->data[o + 121] = 6U;
	pdata->data[o + 122] = 6U;
	pdata->data[o + 123] = 6U;
	pdata->data[o + 124] = 6U;
	pdata->data[o + 125] = 6U;
	pdata->data[o + 126] = 6U;
	pdata->data[o + 127] = 6U;
}

void vl53lb_hip_corr1_shape_rectangular(
	int32_t                         filter_latency,
	struct  vl53lb_hip_corr1_hist  *pdata)
{

	int32_t o = filter_latency;

	memset(pdata, 0U, sizeof(struct vl53lb_hip_corr1_hist));
	pdata->no_of_bins = (int32_t)VL53LB_DEF__HIP_HIST_MAX_BINS;

	pdata->data[o + 6] = 8192U;
	pdata->data[o + 7] = 16384U;
	pdata->data[o + 8] = 16384U;
	pdata->data[o + 9] = 16384U;
	pdata->data[o + 10] = 8192U;
}
