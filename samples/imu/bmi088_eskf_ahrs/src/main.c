/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * BMI088 SPI1 power-rail self-check + 1250 Hz high-dynamic 6-state ESKF AHRS
 * + dual-channel embedded SEGGER RTT telemetry:
 *   - Up CH0 ("ESKF_Data"): ~104 Hz FireWater CSV (q[4], RPY[3], temp, |a|, loop_hz)
 *   - Up CH1 ("BootLog"):   detailed step-by-step boot & 1 Hz live diagnostic log
 *
 * Note: PF6 IMU heater PWM is intentionally kept OFF so pure 3.3V supply (~50-80 mA)
 * can boot STM32F407 + BMI088 cleanly without 24V/5V input.
 */

#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <stm32f407xx.h>

#include "eskf_ahrs.h"

#define RTT_UP0_BUF_SIZE 4096U
#define RTT_UP1_BUF_SIZE 4096U

struct rtt_buffer_up {
	const char *sName;
	char *pBuffer;
	uint32_t SizeOfBuffer;
	volatile uint32_t WrOff;
	volatile uint32_t RdOff;
	uint32_t Flags;
};

struct rtt_buffer_down {
	const char *sName;
	char *pBuffer;
	uint32_t SizeOfBuffer;
	volatile uint32_t WrOff;
	volatile uint32_t RdOff;
	uint32_t Flags;
};

struct rtt_control_block {
	char acID[16];
	int32_t MaxNumUpBuffers;
	int32_t MaxNumDownBuffers;
	struct rtt_buffer_up aUp[2];
	struct rtt_buffer_down aDown[1];
};

static char rtt_up0_buf[RTT_UP0_BUF_SIZE];
static char rtt_up1_buf[RTT_UP1_BUF_SIZE];
static char rtt_down0_buf[64];

__attribute__((used, aligned(4)))
struct rtt_control_block _SEGGER_RTT = {
	.acID = "SEGGER RTT",
	.MaxNumUpBuffers = 2,
	.MaxNumDownBuffers = 1,
	.aUp = {
		{
			.sName = "ESKF_Data",
			.pBuffer = rtt_up0_buf,
			.SizeOfBuffer = RTT_UP0_BUF_SIZE,
			.WrOff = 0U,
			.RdOff = 0U,
			.Flags = 0U, /* NO_BLOCK_SKIP */
		},
		{
			.sName = "BootLog",
			.pBuffer = rtt_up1_buf,
			.SizeOfBuffer = RTT_UP1_BUF_SIZE,
			.WrOff = 0U,
			.RdOff = 0U,
			.Flags = 0U, /* NO_BLOCK_SKIP */
		},
	},
	.aDown = {
		{
			.sName = "Terminal",
			.pBuffer = rtt_down0_buf,
			.SizeOfBuffer = sizeof(rtt_down0_buf),
			.WrOff = 0U,
			.RdOff = 0U,
			.Flags = 0U,
		},
	},
};

static void rtt_write_channel(uint32_t ch, const char *data, uint32_t len)
{
	if (ch >= 2U || len == 0U) {
		return;
	}
	struct rtt_buffer_up *up = &_SEGGER_RTT.aUp[ch];
	uint32_t wr = up->WrOff;
	uint32_t rd = up->RdOff;
	uint32_t avail = (rd <= wr) ? (up->SizeOfBuffer - 1U - (wr - rd)) : (rd - wr - 1U);
	if (len > avail) {
		return;
	}
	uint32_t tail = up->SizeOfBuffer - wr;
	if (len <= tail) {
		memcpy(up->pBuffer + wr, data, len);
	} else {
		memcpy(up->pBuffer + wr, data, tail);
		memcpy(up->pBuffer, data + tail, len - tail);
	}
	__DMB();
	up->WrOff = (wr + len) % up->SizeOfBuffer;
}

static void rtt_log_ch1(const char *fmt, ...)
{
	char buf[220];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (n > 0) {
		uint32_t len = (uint32_t)n;
		if (len >= sizeof(buf)) {
			len = (uint32_t)(sizeof(buf) - 1U);
		}
		rtt_write_channel(1U, buf, len);
	}
}

/* Global diagnostic block inspected directly over SWD (mambo_swd_access_symbol) */
struct bmi088_diag_info {
	uint32_t magic;
	uint32_t boot_stage;
	uint32_t sample_count;
	uint32_t spi_timeouts;
	uint32_t pwr_csr;
	uint32_t rcc_csr;
	uint8_t acc_chip_id;
	uint8_t gyro_chip_id;
	uint8_t acc_err_reg;
	uint8_t acc_status;
	float temp_c;
	float acc_g[3];
	float gyro_rad[3];
	float q[4];
	float roll_deg;
	float pitch_deg;
	float yaw_deg;
	float gyro_bias[3];
	float loop_hz;
	float chi_square;
	uint32_t gated_count;
	uint32_t health_ok;
};

__attribute__((used, aligned(4)))
volatile struct bmi088_diag_info g_bmi088_diag = {
	.magic = 0x424D4938U, /* "BMI8" */
};

static const struct pwm_dt_spec led_b = PWM_DT_SPEC_GET(DT_ALIAS(led_blue));
static const struct pwm_dt_spec led_g = PWM_DT_SPEC_GET(DT_ALIAS(led_green));
static const struct pwm_dt_spec led_r = PWM_DT_SPEC_GET(DT_ALIAS(led_red));

#define BMI088_ACC_CHIP_ID   0x00U
#define BMI088_ACC_ERR_REG   0x02U
#define BMI088_ACC_STATUS    0x03U
#define BMI088_ACC_X_LSB     0x12U
#define BMI088_ACC_TEMP_MSB  0x22U
#define BMI088_ACC_CONF      0x40U
#define BMI088_ACC_RANGE     0x41U
#define BMI088_ACC_PWR_CONF  0x7CU
#define BMI088_ACC_PWR_CTRL  0x7DU
#define BMI088_ACC_SOFTRESET 0x7EU

#define BMI088_GYRO_CHIP_ID   0x00U
#define BMI088_GYRO_X_LSB     0x02U
#define BMI088_GYRO_RANGE     0x0FU
#define BMI088_GYRO_BANDWIDTH 0x10U
#define BMI088_GYRO_LPM1      0x11U
#define BMI088_GYRO_SOFTRESET 0x14U

#define BMI088_DEG2RAD        0.017453292519943295f
#define BMI088_ACC_SCALE_24G  (24.0f / 32768.0f)
#define BMI088_GYRO_SCALE_RAD ((2000.0f / 32768.0f) * BMI088_DEG2RAD)

/* Direct Board C SPI1 pin setup: SCK=PB3(AF5), MISO=PB4(AF5), MOSI=PA7(AF5), CS_ACC=PA4, CS_GYRO=PB0 */
static void gpio_set_af5_fast(GPIO_TypeDef *port, uint32_t pin)
{
	uint32_t shift2 = pin * 2U;
	port->MODER = (port->MODER & ~(3U << shift2)) | (2U << shift2);   /* Alternate Function */
	port->OTYPER &= ~(1U << pin);                                     /* Push-Pull */
	port->OSPEEDR = (port->OSPEEDR & ~(3U << shift2)) | (3U << shift2); /* Very High Speed */
	port->PUPDR &= ~(3U << shift2);                                   /* No Pull */
	if (pin < 8U) {
		uint32_t afs = pin * 4U;
		port->AFR[0] = (port->AFR[0] & ~(0xFU << afs)) | (5U << afs);
	} else {
		uint32_t afs = (pin - 8U) * 4U;
		port->AFR[1] = (port->AFR[1] & ~(0xFU << afs)) | (5U << afs);
	}
}

static void gpio_set_output_high(GPIO_TypeDef *port, uint32_t pin)
{
	uint32_t shift2 = pin * 2U;
	port->BSRR = (1U << pin); /* HIGH first */
	port->MODER = (port->MODER & ~(3U << shift2)) | (1U << shift2);   /* General Output */
	port->OTYPER &= ~(1U << pin);
	port->OSPEEDR = (port->OSPEEDR & ~(3U << shift2)) | (3U << shift2);
	port->PUPDR &= ~(3U << shift2);
}

static inline void spi1_cs_acc_low(void)  { GPIOA->BSRR = (1U << (4U + 16U)); }
static inline void spi1_cs_acc_high(void) { GPIOA->BSRR = (1U << 4U); }
static inline void spi1_cs_gyr_low(void)  { GPIOB->BSRR = (1U << (0U + 16U)); }
static inline void spi1_cs_gyr_high(void) { GPIOB->BSRR = (1U << 0U); }

static void spi1_direct_hw_init(void)
{
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
	RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
	__DSB();

	/* Reset SPI1 peripheral cleanly so any previous Zephyr DMA bits are cleared */
	RCC->APB2RSTR |= RCC_APB2RSTR_SPI1RST;
	__DSB();
	RCC->APB2RSTR &= ~RCC_APB2RSTR_SPI1RST;
	__DSB();

	gpio_set_output_high(GPIOA, 4U); /* CS1_ACCEL = PA4 */
	gpio_set_output_high(GPIOB, 0U); /* CS1_GYRO  = PB0 */
	gpio_set_af5_fast(GPIOB, 3U);    /* SPI1_SCK  = PB3 */
	gpio_set_af5_fast(GPIOB, 4U);    /* SPI1_MISO = PB4 */
	gpio_set_af5_fast(GPIOA, 7U);    /* SPI1_MOSI = PA7 */

	/* APB2 = 84 MHz; BR=011b (/16) => 5.25 MHz, Mode 0 (CPOL=0, CPHA=0), 8-bit, Master, SSM/SSI */
	SPI1->CR2 = 0U;
	SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
		    SPI_CR1_BR_1 | SPI_CR1_BR_0 | SPI_CR1_SPE;
	(void)SPI1->SR;
	(void)SPI1->DR;
}

static inline uint8_t spi1_xfer_byte(uint8_t out)
{
	uint32_t guard = 20000U;
	while ((SPI1->SR & SPI_SR_TXE) == 0U) {
		if (--guard == 0U) {
			g_bmi088_diag.spi_timeouts++;
			return 0xFFU;
		}
	}
	*(__IO uint8_t *)&SPI1->DR = out;
	guard = 20000U;
	while ((SPI1->SR & SPI_SR_RXNE) == 0U) {
		if (--guard == 0U) {
			g_bmi088_diag.spi_timeouts++;
			return 0xFFU;
		}
	}
	return *(__IO uint8_t *)&SPI1->DR;
}

static void bmi_acc_write(uint8_t reg, uint8_t val)
{
	spi1_cs_acc_low();
	(void)spi1_xfer_byte((uint8_t)(reg & 0x7FU));
	(void)spi1_xfer_byte(val);
	spi1_cs_acc_high();
}

static void bmi_acc_read(uint8_t reg, uint8_t *out, size_t len)
{
	spi1_cs_acc_low();
	(void)spi1_xfer_byte((uint8_t)(reg | 0x80U));
	(void)spi1_xfer_byte(0x00U); /* BMI088 Accel dummy byte */
	for (size_t i = 0; i < len; i++) {
		out[i] = spi1_xfer_byte(0x00U);
	}
	spi1_cs_acc_high();
}

static void bmi_gyro_write(uint8_t reg, uint8_t val)
{
	spi1_cs_gyr_low();
	(void)spi1_xfer_byte((uint8_t)(reg & 0x7FU));
	(void)spi1_xfer_byte(val);
	spi1_cs_gyr_high();
}

static void bmi_gyro_read(uint8_t reg, uint8_t *out, size_t len)
{
	spi1_cs_gyr_low();
	(void)spi1_xfer_byte((uint8_t)(reg | 0x80U));
	for (size_t i = 0; i < len; i++) {
		out[i] = spi1_xfer_byte(0x00U);
	}
	spi1_cs_gyr_high();
}

static void bmi088_read_fast(float accel_g[3], float gyro_rad[3], float *temp_c, bool read_temp)
{
	uint8_t ab[6];
	uint8_t gb[6];

	bmi_acc_read(BMI088_ACC_X_LSB, ab, 6);
	bmi_gyro_read(BMI088_GYRO_X_LSB, gb, 6);

	int16_t ax = (int16_t)(((uint16_t)ab[1] << 8) | ab[0]);
	int16_t ay = (int16_t)(((uint16_t)ab[3] << 8) | ab[2]);
	int16_t az = (int16_t)(((uint16_t)ab[5] << 8) | ab[4]);
	accel_g[0] = (float)ax * BMI088_ACC_SCALE_24G;
	accel_g[1] = (float)ay * BMI088_ACC_SCALE_24G;
	accel_g[2] = (float)az * BMI088_ACC_SCALE_24G;

	int16_t gx = (int16_t)(((uint16_t)gb[1] << 8) | gb[0]);
	int16_t gy = (int16_t)(((uint16_t)gb[3] << 8) | gb[2]);
	int16_t gz = (int16_t)(((uint16_t)gb[5] << 8) | gb[4]);
	gyro_rad[0] = (float)gx * BMI088_GYRO_SCALE_RAD;
	gyro_rad[1] = (float)gy * BMI088_GYRO_SCALE_RAD;
	gyro_rad[2] = (float)gz * BMI088_GYRO_SCALE_RAD;

	if (read_temp) {
		uint8_t tb[2] = {0};
		bmi_acc_read(BMI088_ACC_TEMP_MSB, tb, 2);
		int16_t temp_raw = (int16_t)(((uint16_t)tb[0] << 3) | ((uint16_t)tb[1] >> 5));
		if (temp_raw > 1023) {
			temp_raw -= 2048;
		}
		*temp_c = (float)temp_raw * 0.125f + 23.0f;
	}
}

static void set_rgb(uint32_t r_pct, uint32_t g_pct, uint32_t b_pct)
{
	if (device_is_ready(led_r.dev)) {
		pwm_set_dt(&led_r, led_r.period, (led_r.period * r_pct) / 100U);
		pwm_set_dt(&led_g, led_g.period, (led_g.period * g_pct) / 100U);
		pwm_set_dt(&led_b, led_b.period, (led_b.period * b_pct) / 100U);
	}
}

static int bmi088_hw_init(void)
{
	g_bmi088_diag.boot_stage = 2U;
	rtt_log_ch1("[BOOT 2] Init direct SPI1 (PB3/PB4/PA7 AF5, CS_ACC=PA4, CS_GYRO=PB0, 5.25MHz)\n");
	spi1_direct_hw_init();
	k_msleep(5);

	/* Dummy CS toggle switches BMI088 Accel from default I2C mode to SPI mode */
	uint8_t dummy = 0, pre_acc_id = 0, pre_gyro_id = 0;
	bmi_acc_read(BMI088_ACC_CHIP_ID, &dummy, 1);
	k_msleep(2);
	bmi_acc_read(BMI088_ACC_CHIP_ID, &pre_acc_id, 1);
	bmi_gyro_read(BMI088_GYRO_CHIP_ID, &pre_gyro_id, 1);
	rtt_log_ch1("[BOOT 3] Pre-reset probe: ACC_ID=0x%02X GYRO_ID=0x%02X timeouts=%u\n",
		    pre_acc_id, pre_gyro_id, (unsigned int)g_bmi088_diag.spi_timeouts);

	/* Soft reset Accel & wake from suspend -> +/-24g @ 1600 Hz */
	g_bmi088_diag.boot_stage = 3U;
	bmi_acc_write(BMI088_ACC_SOFTRESET, 0xB6U);
	k_msleep(50);
	bmi_acc_read(BMI088_ACC_CHIP_ID, &dummy, 1); /* re-enter SPI mode after softreset */
	k_msleep(2);
	bmi_acc_write(BMI088_ACC_PWR_CONF, 0x00U);   /* Active mode */
	k_msleep(5);
	bmi_acc_write(BMI088_ACC_PWR_CTRL, 0x04U);   /* Enable accelerometer */
	k_msleep(50);
	bmi_acc_write(BMI088_ACC_CONF, 0xACU);       /* Normal OSR, 1600 Hz ODR */
	bmi_acc_write(BMI088_ACC_RANGE, 0x03U);      /* +/- 24g */
	k_msleep(5);

	/* Soft reset Gyro -> +/-2000 dps @ 2000 Hz ODR / 230 Hz BW */
	g_bmi088_diag.boot_stage = 4U;
	bmi_gyro_write(BMI088_GYRO_SOFTRESET, 0xB6U);
	k_msleep(50);
	bmi_gyro_write(BMI088_GYRO_LPM1, 0x00U);      /* Normal mode */
	bmi_gyro_write(BMI088_GYRO_RANGE, 0x00U);     /* +/- 2000 dps */
	bmi_gyro_write(BMI088_GYRO_BANDWIDTH, 0x01U); /* 2000 Hz ODR / 230 Hz BW */
	k_msleep(10);

	uint8_t acc_id = 0, gyro_id = 0, acc_err = 0, acc_st = 0;
	bmi_acc_read(BMI088_ACC_CHIP_ID, &acc_id, 1);
	bmi_gyro_read(BMI088_GYRO_CHIP_ID, &gyro_id, 1);
	bmi_acc_read(BMI088_ACC_ERR_REG, &acc_err, 1);
	bmi_acc_read(BMI088_ACC_STATUS, &acc_st, 1);

	g_bmi088_diag.acc_chip_id = acc_id;
	g_bmi088_diag.gyro_chip_id = gyro_id;
	g_bmi088_diag.acc_err_reg = acc_err;
	g_bmi088_diag.acc_status = acc_st;
	g_bmi088_diag.pwr_csr = PWR->CSR;
	g_bmi088_diag.rcc_csr = RCC->CSR;

	rtt_log_ch1("[BOOT 4] Post-init: ACC_ID=0x%02X(exp 0x1E) GYRO_ID=0x%02X(exp 0x0F) "
		    "ACC_ERR=0x%02X ACC_ST=0x%02X timeouts=%u\n",
		    acc_id, gyro_id, acc_err, acc_st, (unsigned int)g_bmi088_diag.spi_timeouts);

	if (acc_id == 0x1EU && gyro_id == 0x0FU) {
		g_bmi088_diag.health_ok = 1U;
		return 0;
	}
	g_bmi088_diag.health_ok = 0U;
	return -EIO;
}

static K_SEM_DEFINE(imu_sem, 0, 1);
static struct k_timer imu_timer;
static K_THREAD_STACK_DEFINE(imu_thread_stack, 4096);
static struct k_thread imu_thread_data;

static void imu_timer_expiry(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	k_sem_give(&imu_sem);
}

static void imu_eskf_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	g_bmi088_diag.boot_stage = 5U;
	float acc_avg[3] = {0};
	float gyro_avg[3] = {0};
	float temp_c = 25.0f;

	if (g_bmi088_diag.health_ok) {
		rtt_log_ch1("[BOOT 5] Calibrating stationary gyro bias (250 samples @ 800us)...\n");
		for (int i = 0; i < 250; i++) {
			float a[3], g[3];
			bmi088_read_fast(a, g, &temp_c, (i == 0));
			for (int k = 0; k < 3; k++) {
				acc_avg[k] += a[k];
				gyro_avg[k] += g[k];
			}
			k_busy_wait(800);
		}
		for (int k = 0; k < 3; k++) {
			acc_avg[k] *= (1.0f / 250.0f);
			gyro_avg[k] *= (1.0f / 250.0f);
		}
		rtt_log_ch1("[BOOT 5] Calib done: acc=(%.3f,%.3f,%.3f)g gyro_bias=(%.4f,%.4f,%.4f)rad/s temp=%.2fC\n",
			    (double)acc_avg[0], (double)acc_avg[1], (double)acc_avg[2],
			    (double)gyro_avg[0], (double)gyro_avg[1], (double)gyro_avg[2],
			    (double)temp_c);
	} else {
		acc_avg[2] = 1.0f;
		rtt_log_ch1("[BOOT 5] WARNING: BMI088 not detected (ACC=0x%02X GYRO=0x%02X); check 3.3V power/SPI1!\n",
			    g_bmi088_diag.acc_chip_id, g_bmi088_diag.gyro_chip_id);
	}

	eskf_ahrs_t eskf;
	eskf_ahrs_init(&eskf, acc_avg, gyro_avg);

	g_bmi088_diag.boot_stage = 6U;
	rtt_log_ch1("[BOOT 6] Starting 1250 Hz high-dynamic ESKF loop (CH0=CSV, CH1=1Hz status)...\n");

	k_timer_init(&imu_timer, imu_timer_expiry, NULL);
	k_timer_start(&imu_timer, K_USEC(800), K_USEC(800));

	uint32_t last_cyc = k_cycle_get_32();
	uint32_t rate_win_cyc = last_cyc;
	uint32_t rate_win_cnt = 0U;
	uint32_t tick = 0U;
	float loop_hz = 1250.0f;
	char line[160];

	while (1) {
		k_sem_take(&imu_sem, K_FOREVER);

		float acc_g[3] = {0.0f, 0.0f, 1.0f};
		float gyro_rad[3] = {0.0f, 0.0f, 0.0f};
		if (g_bmi088_diag.health_ok) {
			bmi088_read_fast(acc_g, gyro_rad, &temp_c, (tick % 125U) == 0U);
		}

		uint32_t now_cyc = k_cycle_get_32();
		float dt = (float)k_cyc_to_us_near32(now_cyc - last_cyc) * 1e-6f;
		last_cyc = now_cyc;
		if (dt <= 0.0f || dt > 0.02f) {
			dt = 0.0008f;
		}

		rate_win_cnt++;
		uint32_t win_us = k_cyc_to_us_near32(now_cyc - rate_win_cyc);
		if (win_us >= 250000U) {
			loop_hz = (float)rate_win_cnt * 1e6f / (float)win_us;
			rate_win_cnt = 0U;
			rate_win_cyc = now_cyc;
		}

		eskf_ahrs_predict(&eskf, gyro_rad, dt);
		float gx = gyro_rad[0] - eskf.gyro_bias[0];
		float gy = gyro_rad[1] - eskf.gyro_bias[1];
		float gz = gyro_rad[2] - eskf.gyro_bias[2];
		float gyro_norm = sqrtf(gx * gx + gy * gy + gz * gz);
		eskf_ahrs_update_accel(&eskf, acc_g, gyro_norm);

		tick++;
		g_bmi088_diag.sample_count = tick;
		g_bmi088_diag.temp_c = temp_c;
		g_bmi088_diag.loop_hz = loop_hz;
		g_bmi088_diag.chi_square = eskf.last_chi_square;
		g_bmi088_diag.gated_count = eskf.gated_count;
		for (int k = 0; k < 3; k++) {
			g_bmi088_diag.acc_g[k] = acc_g[k];
			g_bmi088_diag.gyro_rad[k] = gyro_rad[k];
			g_bmi088_diag.gyro_bias[k] = eskf.gyro_bias[k];
		}
		for (int k = 0; k < 4; k++) {
			g_bmi088_diag.q[k] = eskf.q[k];
		}
		g_bmi088_diag.roll_deg = eskf.roll_deg;
		g_bmi088_diag.pitch_deg = eskf.pitch_deg;
		g_bmi088_diag.yaw_deg = eskf.yaw_deg;

		/* CH0 (~104 Hz): FireWater CSV -> q[4], RPY[3], temp_c, |a|_g, loop_hz */
		if ((tick % 12U) == 0U) {
			int n = snprintf(line, sizeof(line),
					 "%.5f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%.2f,%.3f,%.1f\n",
					 (double)eskf.q[0], (double)eskf.q[1], (double)eskf.q[2],
					 (double)eskf.q[3], (double)eskf.roll_deg,
					 (double)eskf.pitch_deg, (double)eskf.yaw_deg,
					 (double)temp_c, (double)eskf.last_acc_norm_g,
					 (double)loop_hz);
			if (n > 0) {
				rtt_write_channel(0U, line, (uint32_t)n);
			}
		}

		/* CH1 (1 Hz): live diagnostic summary so attaching anytime shows full health */
		if ((tick % 1250U) == 0U) {
			rtt_log_ch1("[LIVE t=%us] hz=%.1f HEALTH=%u ACC=0x%02X GYRO=0x%02X "
				    "T=%.2fC |a|=%.3fg RPY=(%.2f,%.2f,%.2f) chi2=%.3f PWR=0x%08X\n",
				    (unsigned int)(tick / 1250U), (double)loop_hz,
				    (unsigned int)g_bmi088_diag.health_ok,
				    g_bmi088_diag.acc_chip_id, g_bmi088_diag.gyro_chip_id,
				    (double)temp_c, (double)eskf.last_acc_norm_g,
				    (double)eskf.roll_deg, (double)eskf.pitch_deg,
				    (double)eskf.yaw_deg, (double)eskf.last_chi_square,
				    (unsigned int)g_bmi088_diag.pwr_csr);
		}
	}
}

int main(void)
{
	g_bmi088_diag.boot_stage = 1U;
	g_bmi088_diag.pwr_csr = PWR->CSR;
	g_bmi088_diag.rcc_csr = RCC->CSR;

	rtt_log_ch1("\n=== [BOOT 0] Mambo BMI088 1250Hz ESKF AHRS ===\n");
	rtt_log_ch1("[BOOT 1] STM32F407 alive! SYSCLK=%uHz PWR_CSR=0x%08X (PVDO=%u) RCC_CSR=0x%08X\n",
		    (unsigned int)CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC,
		    (unsigned int)g_bmi088_diag.pwr_csr,
		    (unsigned int)((g_bmi088_diag.pwr_csr & PWR_CSR_PVDO) ? 1U : 0U),
		    (unsigned int)g_bmi088_diag.rcc_csr);

	k_msleep(20);
	int init_rc = bmi088_hw_init();

	k_thread_create(&imu_thread_data, imu_thread_stack,
			K_THREAD_STACK_SIZEOF(imu_thread_stack),
			imu_eskf_thread, NULL, NULL, NULL,
			K_PRIO_COOP(2), 0, K_NO_WAIT);

	/* Low-priority heartbeat LED loop: cyan-green breathe when OK, red blink on error */
	uint32_t phase = 0U;
	while (1) {
		if (init_rc == 0 && g_bmi088_diag.health_ok) {
			set_rgb(0, (phase & 1U) ? 35U : 10U, 20U);
		} else {
			set_rgb((phase & 1U) ? 50U : 5U, 0, 0);
		}
		phase++;
		k_msleep(500);
	}
}
