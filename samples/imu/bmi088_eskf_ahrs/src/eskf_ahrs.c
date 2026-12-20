/*
 * SPDX-License-Identifier: Apache-2.0
 */

#include "eskf_ahrs.h"

#include <math.h>
#include <string.h>

#define ESKF_RAD2DEG          57.29577951308232f
#define ESKF_CHI2_FREEZE_BIAS 6.5f
#define ESKF_CHI2_REJECT      18.0f
#define ESKF_P_ATT_MIN        1.0e-8f
#define ESKF_P_ATT_MAX        0.5f
#define ESKF_P_BIAS_MIN       1.0e-10f
#define ESKF_P_BIAS_MAX       1.0e-2f

static void quat_normalize(float q[4])
{
	float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
	if (!isfinite(n2) || n2 < 1e-12f) {
		q[0] = 1.0f;
		q[1] = 0.0f;
		q[2] = 0.0f;
		q[3] = 0.0f;
		return;
	}
	float inv = 1.0f / sqrtf(n2);
	q[0] *= inv;
	q[1] *= inv;
	q[2] *= inv;
	q[3] *= inv;
}

static void quat_mul(const float a[4], const float b[4], float out[4])
{
	out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
	out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
	out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
	out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

static void quat_from_rotvec(const float dtheta[3], float dq[4])
{
	float ang = sqrtf(dtheta[0] * dtheta[0] + dtheta[1] * dtheta[1] + dtheta[2] * dtheta[2]);
	if (!isfinite(ang) || ang < 1e-6f) {
		dq[0] = 1.0f;
		dq[1] = isfinite(dtheta[0]) ? 0.5f * dtheta[0] : 0.0f;
		dq[2] = isfinite(dtheta[1]) ? 0.5f * dtheta[1] : 0.0f;
		dq[3] = isfinite(dtheta[2]) ? 0.5f * dtheta[2] : 0.0f;
	} else {
		float half = 0.5f * ang;
		float s = sinf(half) / ang;
		dq[0] = cosf(half);
		dq[1] = dtheta[0] * s;
		dq[2] = dtheta[1] * s;
		dq[3] = dtheta[2] * s;
	}
	quat_normalize(dq);
}

static void update_euler(eskf_ahrs_t *st)
{
	float qw = st->q[0], qx = st->q[1], qy = st->q[2], qz = st->q[3];

	float sinr_cosp = 2.0f * (qw * qx + qy * qz);
	float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
	st->roll_deg = atan2f(sinr_cosp, cosr_cosp) * ESKF_RAD2DEG;

	float sinp = 2.0f * (qw * qy - qz * qx);
	if (sinp >= 1.0f) {
		st->pitch_deg = 90.0f;
	} else if (sinp <= -1.0f) {
		st->pitch_deg = -90.0f;
	} else {
		st->pitch_deg = asinf(sinp) * ESKF_RAD2DEG;
	}

	float siny_cosp = 2.0f * (qw * qz + qx * qy);
	float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
	st->yaw_deg = atan2f(siny_cosp, cosy_cosp) * ESKF_RAD2DEG;
}

static bool invert_3x3(const float m[3][3], float inv[3][3])
{
	float c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
	float c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
	float c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
	float det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
	if (!isfinite(det) || fabsf(det) < 1e-12f) {
		return false;
	}
	float id = 1.0f / det;
	inv[0][0] = c00 * id;
	inv[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * id;
	inv[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * id;
	inv[1][0] = c01 * id;
	inv[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * id;
	inv[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * id;
	inv[2][0] = c02 * id;
	inv[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * id;
	inv[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * id;
	return true;
}

static void reset_covariance(float P[6][6])
{
	memset(P, 0, sizeof(float) * 36U);
	for (int i = 0; i < 3; i++) {
		P[i][i] = 1.0e-2f;
		P[i + 3][i + 3] = 1.0e-4f;
	}
}

static void sanitize_and_symmetrize_P(float P[6][6])
{
	for (int i = 0; i < 6; i++) {
		for (int j = 0; j < 6; j++) {
			if (!isfinite(P[i][j])) {
				reset_covariance(P);
				return;
			}
		}
	}
	for (int i = 0; i < 6; i++) {
		float lo = (i < 3) ? ESKF_P_ATT_MIN : ESKF_P_BIAS_MIN;
		float hi = (i < 3) ? ESKF_P_ATT_MAX : ESKF_P_BIAS_MAX;
		if (P[i][i] < lo) {
			P[i][i] = lo;
		} else if (P[i][i] > hi) {
			P[i][i] = hi;
		}
	}
	for (int i = 0; i < 6; i++) {
		for (int j = i + 1; j < 6; j++) {
			float avg = 0.5f * (P[i][j] + P[j][i]);
			/* Cauchy-Schwarz bound |P_ij| <= 0.98 * sqrt(P_ii * P_jj) preserves SPD */
			float max_cov = 0.98f * sqrtf(P[i][i] * P[j][j]);
			if (avg > max_cov) {
				avg = max_cov;
			} else if (avg < -max_cov) {
				avg = -max_cov;
			}
			P[i][j] = avg;
			P[j][i] = avg;
		}
	}
}

void eskf_ahrs_init(eskf_ahrs_t *st, const float accel_g[3], const float gyro_bias_rad[3])
{
	memset(st, 0, sizeof(*st));
	st->q_gyro = 1.2e-3f;
	st->q_bias = 1.0e-6f;
	st->r_accel_base = 3.0e-2f;

	if (gyro_bias_rad != NULL) {
		st->gyro_bias[0] = gyro_bias_rad[0];
		st->gyro_bias[1] = gyro_bias_rad[1];
		st->gyro_bias[2] = gyro_bias_rad[2];
	}

	float ax = accel_g[0], ay = accel_g[1], az = accel_g[2];
	float norm = sqrtf(ax * ax + ay * ay + az * az);
	st->last_acc_norm_g = norm;

	if (norm > 0.2f) {
		float roll = atan2f(ay, az);
		float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
		float cr = cosf(0.5f * roll), sr = sinf(0.5f * roll);
		float cp = cosf(0.5f * pitch), sp = sinf(0.5f * pitch);
		st->q[0] = cr * cp;
		st->q[1] = sr * cp;
		st->q[2] = cr * sp;
		st->q[3] = -sr * sp;
	} else {
		st->q[0] = 1.0f;
	}
	quat_normalize(st->q);
	reset_covariance(st->P);
	st->initialized = true;
	update_euler(st);
}

void eskf_ahrs_predict(eskf_ahrs_t *st, const float gyro_rad[3], float dt)
{
	if (!st->initialized || dt <= 0.0f || dt > 0.05f) {
		return;
	}

	float w[3] = {
		gyro_rad[0] - st->gyro_bias[0],
		gyro_rad[1] - st->gyro_bias[1],
		gyro_rad[2] - st->gyro_bias[2],
	};

	/* Two-sample coning compensation: dphi = w*dt + (1/12)*(w_prev x w)*dt^2 */
	float dtheta[3] = {w[0] * dt, w[1] * dt, w[2] * dt};
	if (st->has_prev_omega) {
		float k = (1.0f / 12.0f) * dt * dt;
		dtheta[0] += k * (st->prev_omega[1] * w[2] - st->prev_omega[2] * w[1]);
		dtheta[1] += k * (st->prev_omega[2] * w[0] - st->prev_omega[0] * w[2]);
		dtheta[2] += k * (st->prev_omega[0] * w[1] - st->prev_omega[1] * w[0]);
	}
	st->prev_omega[0] = w[0];
	st->prev_omega[1] = w[1];
	st->prev_omega[2] = w[2];
	st->has_prev_omega = true;

	float dq[4];
	float q_new[4];
	quat_from_rotvec(dtheta, dq);
	quat_mul(st->q, dq, q_new);
	quat_normalize(q_new);
	memcpy(st->q, q_new, sizeof(st->q));

	float F[6][6];
	memset(F, 0, sizeof(F));
	for (int i = 0; i < 6; i++) {
		F[i][i] = 1.0f;
	}
	F[0][1] = dtheta[2];
	F[0][2] = -dtheta[1];
	F[1][0] = -dtheta[2];
	F[1][2] = dtheta[0];
	F[2][0] = dtheta[1];
	F[2][1] = -dtheta[0];
	F[0][3] = -dt;
	F[1][4] = -dt;
	F[2][5] = -dt;

	float FP[6][6] = {0};
	for (int i = 0; i < 6; i++) {
		for (int j = 0; j < 6; j++) {
			float sum = 0.0f;
			for (int k = 0; k < 6; k++) {
				sum += F[i][k] * st->P[k][j];
			}
			FP[i][j] = sum;
		}
	}
	float P_next[6][6] = {0};
	for (int i = 0; i < 6; i++) {
		for (int j = 0; j < 6; j++) {
			float sum = 0.0f;
			for (int k = 0; k < 6; k++) {
				sum += FP[i][k] * F[j][k];
			}
			P_next[i][j] = sum;
		}
	}

	float qg = st->q_gyro * dt;
	float qb = st->q_bias * dt;
	for (int i = 0; i < 3; i++) {
		P_next[i][i] += qg;
		P_next[i + 3][i + 3] += qb;
	}
	sanitize_and_symmetrize_P(P_next);
	memcpy(st->P, P_next, sizeof(st->P));
	update_euler(st);
}

void eskf_ahrs_update_accel(eskf_ahrs_t *st, const float accel_g[3], float gyro_norm_rad)
{
	if (!st->initialized) {
		eskf_ahrs_init(st, accel_g, NULL);
		return;
	}

	float ax = accel_g[0], ay = accel_g[1], az = accel_g[2];
	float norm = sqrtf(ax * ax + ay * ay + az * az);
	st->last_acc_norm_g = norm;
	if (!isfinite(norm) || norm < 0.25f || norm > 2.8f) {
		st->bias_frozen = true;
		st->gated_count++;
		return;
	}

	float inv_n = 1.0f / norm;
	float z[3] = {ax * inv_n, ay * inv_n, az * inv_n};

	float qw = st->q[0], qx = st->q[1], qy = st->q[2], qz = st->q[3];
	float g_hat[3] = {
		2.0f * (qx * qz - qw * qy),
		2.0f * (qy * qz + qw * qx),
		qw * qw - qx * qx - qy * qy + qz * qz,
	};

	float y[3] = {z[0] - g_hat[0], z[1] - g_hat[1], z[2] - g_hat[2]};

	float H[3][6] = {
		{0.0f, -g_hat[2], g_hat[1], 0.0f, 0.0f, 0.0f},
		{g_hat[2], 0.0f, -g_hat[0], 0.0f, 0.0f, 0.0f},
		{-g_hat[1], g_hat[0], 0.0f, 0.0f, 0.0f, 0.0f},
	};

	/* Dual adaptive noise scaling for linear accel & high angular rate */
	float dev = fabsf(norm - 1.0f);
	float r_eff = st->r_accel_base *
		      (1.0f + 60.0f * dev * dev + 2.5f * gyro_norm_rad * gyro_norm_rad);

	float HP[3][6] = {0};
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 6; j++) {
			float sum = 0.0f;
			for (int k = 0; k < 3; k++) {
				sum += H[i][k] * st->P[k][j];
			}
			HP[i][j] = sum;
		}
	}

	float S[3][3] = {0};
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			float sum = 0.0f;
			for (int k = 0; k < 3; k++) {
				sum += HP[i][k] * H[j][k];
			}
			S[i][j] = sum + ((i == j) ? r_eff : 0.0f);
		}
	}

	float S_inv[3][3];
	if (!invert_3x3(S, S_inv)) {
		reset_covariance(st->P);
		return;
	}

	/* Chi-square maneuver gate: chi2 = y^T * S^-1 * y */
	float Sy[3] = {
		S_inv[0][0] * y[0] + S_inv[0][1] * y[1] + S_inv[0][2] * y[2],
		S_inv[1][0] * y[0] + S_inv[1][1] * y[1] + S_inv[1][2] * y[2],
		S_inv[2][0] * y[0] + S_inv[2][1] * y[1] + S_inv[2][2] * y[2],
	};
	float chi2 = y[0] * Sy[0] + y[1] * Sy[1] + y[2] * Sy[2];
	if (!isfinite(chi2) || chi2 < 0.0f) {
		reset_covariance(st->P);
		return;
	}
	st->last_chi_square = chi2;

	if (chi2 > ESKF_CHI2_REJECT) {
		st->bias_frozen = true;
		st->gated_count++;
		return;
	}

	bool freeze_bias = (dev > 0.18f) || (gyro_norm_rad > 1.2f) || (chi2 > ESKF_CHI2_FREEZE_BIAS);
	st->bias_frozen = freeze_bias;

	float PHt[6][3] = {0};
	for (int i = 0; i < 6; i++) {
		for (int j = 0; j < 3; j++) {
			float sum = 0.0f;
			for (int k = 0; k < 3; k++) {
				sum += st->P[i][k] * H[j][k];
			}
			PHt[i][j] = sum;
		}
	}

	float K[6][3] = {0};
	for (int i = 0; i < 6; i++) {
		for (int j = 0; j < 3; j++) {
			K[i][j] = PHt[i][0] * S_inv[0][j] + PHt[i][1] * S_inv[1][j] +
				  PHt[i][2] * S_inv[2][j];
		}
	}
	if (freeze_bias) {
		for (int i = 3; i < 6; i++) {
			K[i][0] = 0.0f;
			K[i][1] = 0.0f;
			K[i][2] = 0.0f;
		}
	}

	float dx[6] = {0};
	for (int i = 0; i < 6; i++) {
		dx[i] = K[i][0] * y[0] + K[i][1] * y[1] + K[i][2] * y[2];
		if (!isfinite(dx[i])) {
			reset_covariance(st->P);
			return;
		}
	}

	/* Clamp single-step attitude correction for numeric robustness */
	for (int i = 0; i < 3; i++) {
		if (dx[i] > 0.25f) {
			dx[i] = 0.25f;
		} else if (dx[i] < -0.25f) {
			dx[i] = -0.25f;
		}
	}

	float dq[4];
	float q_new[4];
	quat_from_rotvec(dx, dq);
	quat_mul(st->q, dq, q_new);
	quat_normalize(q_new);
	memcpy(st->q, q_new, sizeof(st->q));

	for (int i = 0; i < 3; i++) {
		st->gyro_bias[i] += dx[i + 3];
		if (st->gyro_bias[i] > 0.25f) {
			st->gyro_bias[i] = 0.25f;
		} else if (st->gyro_bias[i] < -0.25f) {
			st->gyro_bias[i] = -0.25f;
		}
	}

	/* Strictly positive-definite Joseph covariance update:
	 * P_upd = (I - K*H) * P * (I - K*H)^T + K * (r_eff * I3) * K^T
	 */
	float IKH[6][6];
	for (int i = 0; i < 6; i++) {
		for (int j = 0; j < 6; j++) {
			float kh = (j < 3) ? (K[i][0] * H[0][j] + K[i][1] * H[1][j] + K[i][2] * H[2][j])
					   : 0.0f;
			IKH[i][j] = ((i == j) ? 1.0f : 0.0f) - kh;
		}
	}
	float tmp[6][6] = {0};
	for (int i = 0; i < 6; i++) {
		for (int j = 0; j < 6; j++) {
			float sum = 0.0f;
			for (int k = 0; k < 6; k++) {
				sum += IKH[i][k] * st->P[k][j];
			}
			tmp[i][j] = sum;
		}
	}
	float P_upd[6][6] = {0};
	for (int i = 0; i < 6; i++) {
		for (int j = 0; j < 6; j++) {
			float sum = 0.0f;
			for (int k = 0; k < 6; k++) {
				sum += tmp[i][k] * IKH[j][k];
			}
			float krk = r_eff * (K[i][0] * K[j][0] + K[i][1] * K[j][1] + K[i][2] * K[j][2]);
			P_upd[i][j] = sum + krk;
		}
	}

	/* Full 6x6 tangent-space reset: G_tilde = diag(G, I3), P = G_tilde * P_upd * G_tilde^T */
	float G[3][3] = {
		{1.0f, 0.5f * dx[2], -0.5f * dx[1]},
		{-0.5f * dx[2], 1.0f, 0.5f * dx[0]},
		{0.5f * dx[1], -0.5f * dx[0], 1.0f},
	};
	float P_rst[6][6];
	memcpy(P_rst, P_upd, sizeof(P_rst));

	/* Upper-left 3x3: G * P_att * G^T */
	float GP[3][3] = {0};
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			GP[i][j] = G[i][0] * P_upd[0][j] + G[i][1] * P_upd[1][j] +
				   G[i][2] * P_upd[2][j];
		}
	}
	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			P_rst[i][j] = GP[i][0] * G[j][0] + GP[i][1] * G[j][1] +
				      GP[i][2] * G[j][2];
		}
	}
	/* Cross blocks: P_ab <- G * P_ab, P_ba <- P_ba * G^T */
	for (int i = 0; i < 3; i++) {
		for (int j = 3; j < 6; j++) {
			float val = G[i][0] * P_upd[0][j] + G[i][1] * P_upd[1][j] +
				    G[i][2] * P_upd[2][j];
			P_rst[i][j] = val;
			P_rst[j][i] = val;
		}
	}

	sanitize_and_symmetrize_P(P_rst);
	memcpy(st->P, P_rst, sizeof(st->P));

	st->update_count++;
	update_euler(st);
}

void eskf_ahrs_get_euler_deg(const eskf_ahrs_t *st, float *roll_deg, float *pitch_deg,
			     float *yaw_deg)
{
	if (roll_deg) {
		*roll_deg = st->roll_deg;
	}
	if (pitch_deg) {
		*pitch_deg = st->pitch_deg;
	}
	if (yaw_deg) {
		*yaw_deg = st->yaw_deg;
	}
}
