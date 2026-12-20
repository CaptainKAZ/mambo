/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * High-dynamic (>=1000 Hz) 6-state Error-State Kalman Filter (ESKF) AHRS
 * for BMI088 6-axis IMU with two-sample coning compensation, adaptive
 * acceleration/rate noise scaling, and chi-square maneuver gating.
 */

#ifndef BMI088_ESKF_AHRS_H_
#define BMI088_ESKF_AHRS_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
	float q[4];
	float gyro_bias[3];
	float prev_omega[3];
	float P[6][6];

	float q_gyro;
	float q_bias;
	float r_accel_base;

	float roll_deg;
	float pitch_deg;
	float yaw_deg;

	float last_acc_norm_g;
	float last_chi_square;
	bool has_prev_omega;
	bool bias_frozen;
	bool initialized;
	uint32_t update_count;
	uint32_t gated_count;
} eskf_ahrs_t;

void eskf_ahrs_init(eskf_ahrs_t *st, const float accel_g[3], const float gyro_bias_rad[3]);
void eskf_ahrs_predict(eskf_ahrs_t *st, const float gyro_rad[3], float dt);
void eskf_ahrs_update_accel(eskf_ahrs_t *st, const float accel_g[3], float gyro_norm_rad);
void eskf_ahrs_get_euler_deg(const eskf_ahrs_t *st, float *roll_deg, float *pitch_deg,
			     float *yaw_deg);

#endif /* BMI088_ESKF_AHRS_H_ */
