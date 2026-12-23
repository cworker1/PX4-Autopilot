/****************************************************************************
 *
 *   Copyright (c) 2022-2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file MS5837.cpp
 * Driver for the MS5837 (02BA / 30BA) water depth pressure sensor connected via I2C.
 * Publishes isolated CrossMediaDepth uORB topic (never pollutes sensor_baro / EKF2)
 * and streams DEBUG_VECT ("ms5837") at 10 Hz for live inspection in QGC.
 */

#include "MS5837.hpp"

#include <math.h>
#include <string.h>

MS5837::MS5837(const I2CSPIDriverConfig &config) :
	I2C(config),
	I2CSPIDriver(config),
	_param_type_handle(param_find("SENS_MS5837_TYPE")),
	_sample_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": read")),
	_measure_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": measure")),
	_comms_errors(perf_alloc(PC_COUNT, MODULE_NAME": com_err"))
{
	_retries = 3;
}

MS5837::~MS5837()
{
	perf_free(_sample_perf);
	perf_free(_measure_perf);
	perf_free(_comms_errors);
}

void MS5837::_reset_baseline()
{
	_p0_mbar = NAN;
	_p0_accum = 0.0;
	_p0_samples = 0;
	_filt_init = false;
}

void MS5837::_update_params(bool force)
{
	if (!force && !_parameter_update_sub.updated()) {
		return;
	}

	if (!force) {
		parameter_update_s param_upd;
		_parameter_update_sub.copy(&param_upd);
	}

	if (_param_type_handle != PARAM_INVALID) {
		int32_t type_val = 0;

		if (param_get(_param_type_handle, &type_val) == PX4_OK) {
			const uint8_t new_type = (type_val == 1) ? 1 : 0;

			if (new_type != _sensor_type) {
				_sensor_type = new_type;
				_reset_baseline();
			}
		}
	}
}

int MS5837::init()
{
	int ret = I2C::init();

	if (ret != PX4_OK) {
		DEVICE_DEBUG("I2C::init failed (%i)", ret);
		return ret;
	}

	_retries = 2;
	_update_params(true);
	_reset_baseline();

	/* do a first measurement cycle to populate reports with valid data */
	_measure_phase = 0;

	while (true) {
		/* do temperature first */
		if (OK != _measure()) {
			ret = -EIO;
			break;
		}

		px4_usleep(MS5837_CONVERSION_INTERVAL);

		if (OK != _collect()) {
			ret = -EIO;
			break;
		}

		/* now do a pressure measurement */
		if (OK != _measure()) {
			ret = -EIO;
			break;
		}

		px4_usleep(MS5837_CONVERSION_INTERVAL);

		if (OK != _collect()) {
			ret = -EIO;
			break;
		}

		set_device_type(DRV_BARO_DEVTYPE_MS5837);

		ret = OK;
		break;
	}

	if (ret == 0) {
		_start();
	}

	return ret;
}

int MS5837::_reset()
{
	unsigned old_retrycount = _retries;
	uint8_t cmd = MS5837_RESET;

	_retries = 3;
	int result = transfer(&cmd, 1, nullptr, 0);
	_retries = old_retrycount;

	return result;
}

int MS5837::probe()
{
	_retries = 3;

	if (PX4_OK == _probe_address(MS5837_ADDRESS)) {
		return PX4_OK;
	}

	return -EIO;
}

int MS5837::_probe_address(uint8_t address)
{
	set_device_address(address);

	if (PX4_OK != _reset()) {
		return -EIO;
	}

	px4_usleep(5000);

	if (PX4_OK != _read_prom()) {
		return -EIO;
	}

	return PX4_OK;
}

int MS5837::read(unsigned offset, void *data, unsigned count)
{
	union _cvt {
		uint8_t b[4];
		uint32_t w;
	} *cvt = (_cvt *)data;
	uint8_t buf[3];

	/* MS5837 datasheet requires STOP after command byte before START+READ (no Repeated Start) */
	uint8_t cmd = MS5837_ADC_READ;
	int ret = transfer(&cmd, 1, nullptr, 0);

	if (ret == PX4_OK) {
		ret = transfer(nullptr, 0, &buf[0], 3);
	}

	if (ret == PX4_OK) {
		cvt->b[0] = buf[2];
		cvt->b[1] = buf[1];
		cvt->b[2] = buf[0];
		cvt->b[3] = 0;
	}

	return ret;
}

void MS5837::RunImpl()
{
	_update_params(false);

	int ret;

	/* collection phase? */
	if (_collect_phase) {
		ret = _collect();

		if (ret != OK) {
			_reset();
			_collect_phase = false;
			_measure_phase = 0;
			ScheduleDelayed(5000);
			return;
		}

		_collect_phase = false;
	}

	/* measurement phase */
	ret = _measure();

	if (ret != OK) {
		_reset();
		_collect_phase = false;
		_measure_phase = 0;
		ScheduleDelayed(5000);
		return;
	}

	_collect_phase = true;
	ScheduleDelayed(MS5837_CONVERSION_INTERVAL);
}

void MS5837::_start()
{
	_collect_phase = false;
	_measure_phase = 0;
	ScheduleDelayed(MS5837_CONVERSION_INTERVAL);
}

int MS5837::_measure()
{
	perf_begin(_measure_perf);

	unsigned addr = (_measure_phase == 0) ? ADDR_CMD_CONVERT_D2 : ADDR_CMD_CONVERT_D1;
	uint8_t cmd = addr;
	int ret = transfer(&cmd, 1, nullptr, 0);

	if (OK != ret) {
		perf_count(_comms_errors);
	}

	perf_end(_measure_perf);

	return ret;
}

int MS5837::_collect()
{
	uint32_t raw = 0;

	perf_begin(_sample_perf);

	const hrt_abstime timestamp_sample = hrt_absolute_time();
	int ret = read(0, (void *)&raw, 0);

	if (ret < 0) {
		perf_count(_comms_errors);
		perf_end(_sample_perf);
		return ret;
	}

	if (_measure_phase == 0) {
		/* Common first-order temperature calculation */
		const int64_t dT = (int64_t)raw - ((int64_t)_prom.s.c5_reference_temp << 8);
		const int64_t TEMP = 2000 + ((dT * (int64_t)_prom.s.c6_temp_coeff_temp) >> 23);

		/* --- 1) MS5837-02BA datasheet compensation --- */
		int64_t off_02 = ((int64_t)_prom.s.c2_pressure_offset << 17) +
				 (((int64_t)_prom.s.c4_temp_coeff_pres_offset * dT) >> 6);
		int64_t sens_02 = ((int64_t)_prom.s.c1_pressure_sens << 16) +
				  (((int64_t)_prom.s.c3_temp_coeff_pres_sens * dT) >> 7);

		int64_t t2_02 = 0;
		int64_t off2_02 = 0;
		int64_t sens2_02 = 0;

		if (TEMP < 2000) {
			const int64_t f = sq64(TEMP - 2000);
			t2_02 = (11 * sq64(dT)) >> 35;
			off2_02 = (31 * f) >> 3;
			sens2_02 = (63 * f) >> 5;
		}

		_off_02ba = off_02 - off2_02;
		_sens_02ba = sens_02 - sens2_02;
		_temp_02ba_c = (float)(TEMP - t2_02) * 0.01f;

		/* --- 2) MS5837-30BA datasheet compensation --- */
		int64_t off_30 = ((int64_t)_prom.s.c2_pressure_offset << 16) +
				 (((int64_t)_prom.s.c4_temp_coeff_pres_offset * dT) >> 7);
		int64_t sens_30 = ((int64_t)_prom.s.c1_pressure_sens << 15) +
				  (((int64_t)_prom.s.c3_temp_coeff_pres_sens * dT) >> 8);

		int64_t t2_30 = 0;
		int64_t off2_30 = 0;
		int64_t sens2_30 = 0;

		if (TEMP < 2000) {
			const int64_t f = sq64(TEMP - 2000);
			t2_30 = (3 * sq64(dT)) >> 33;
			off2_30 = (3 * f) >> 1;
			sens2_30 = (5 * f) >> 3;

			if (TEMP < -1500) {
				const int64_t f2 = sq64(TEMP + 1500);
				off2_30 += 7 * f2;
				sens2_30 += 4 * f2;
			}

		} else {
			const int64_t f = sq64(TEMP - 2000);
			t2_30 = (2 * sq64(dT)) >> 37;
			off2_30 = f >> 4;
			sens2_30 = 0;
		}

		_off_30ba = off_30 - off2_30;
		_sens_30ba = sens_30 - sens2_30;
		_temp_30ba_c = (float)(TEMP - t2_30) * 0.01f;

	} else {
		/* Compute both variants in mbar for effortless model identification */
		const int64_t p_02_raw = ((((int64_t)raw * _sens_02ba) >> 21) - _off_02ba) >> 15; // 0.01 mbar
		const int64_t p_30_raw = ((((int64_t)raw * _sens_30ba) >> 21) - _off_30ba) >> 13; // 0.1 mbar

		_last_p_02ba_mbar = (float)p_02_raw * 0.01f;
		_last_p_30ba_mbar = (float)p_30_raw * 0.1f;

		const float pressure_mbar = (_sensor_type == 1) ? _last_p_30ba_mbar : _last_p_02ba_mbar;
		const float temp_c = (_sensor_type == 1) ? _temp_30ba_c : _temp_02ba_c;

		_last_pressure_mbar = pressure_mbar;
		_last_temperature_c = temp_c;

		const float max_valid_mbar = (_sensor_type == 1) ? 31000.0f : 2500.0f;
		const bool valid = PX4_ISFINITE(pressure_mbar) && PX4_ISFINITE(temp_c) &&
				   (pressure_mbar > 300.0f) && (pressure_mbar < max_valid_mbar);

		/* Auto-zero atmospheric pressure p0 on the first N valid samples */
		if (valid && !PX4_ISFINITE(_p0_mbar)) {
			if (pressure_mbar > 800.0f && pressure_mbar < 1200.0f) {
				_p0_accum += (double)pressure_mbar;
				_p0_samples++;

				if (_p0_samples >= P0_CALIB_SAMPLES) {
					_p0_mbar = (float)(_p0_accum / (double)_p0_samples);
				}
			}
		}

		float depth_raw_m = 0.0f;

		if (valid && PX4_ISFINITE(_p0_mbar)) {
			depth_raw_m = (pressure_mbar - _p0_mbar) / FRESHWATER_MBAR_PER_M;

			if (!_filt_init) {
				_last_depth_filt_m = depth_raw_m;
				_filt_init = true;

			} else {
				_last_depth_filt_m += DEPTH_LPF_ALPHA * (depth_raw_m - _last_depth_filt_m);
			}
		}

		_last_depth_raw_m = depth_raw_m;

		const hrt_abstime now = hrt_absolute_time();

		cross_media_depth_s msg{};
		msg.timestamp = now;
		msg.timestamp_sample = timestamp_sample;
		msg.device_id = get_device_id();
		msg.sensor_type = _sensor_type;
		msg.pressure_mbar = pressure_mbar;
		msg.p0_mbar = _p0_mbar;
		msg.temperature_c = temp_c;
		msg.depth_raw_m = depth_raw_m;
		msg.depth_filt_m = _last_depth_filt_m;
		msg.error_count = perf_event_count(_comms_errors);
		msg.valid = valid;
		_cross_media_depth_pub.publish(msg);

		/* Stream 10 Hz DEBUG_VECT to QGC MAVLink Inspector: x=pressure_mbar, y=depth_m, z=temp_c */
		if ((now - _last_debug_pub) >= DEBUG_PUB_INTERVAL_US) {
			_last_debug_pub = now;
			debug_vect_s dbg{};
			dbg.timestamp = now;
			strncpy(dbg.name, "ms5837", sizeof(dbg.name));
			dbg.x = pressure_mbar;
			dbg.y = _last_depth_filt_m;
			dbg.z = temp_c;
			_debug_vect_pub.publish(dbg);
		}
	}

	INCREMENT(_measure_phase, MS5837_MEASUREMENT_RATIO + 1);

	perf_end(_sample_perf);

	return OK;
}

void MS5837::print_status()
{
	I2CSPIDriverBase::print_status();
	const uint8_t prom_ver = (uint8_t)((_prom_word0_raw >> 5) & 0x7F);
	PX4_INFO("SENS_MS5837_TYPE: %u (%s) | PROM word0=0x%04x (ver=0x%02x)",
		 (unsigned)_sensor_type,
		 (_sensor_type == 1) ? "30BA" : "02BA",
		 (unsigned)_prom_word0_raw,
		 (unsigned)prom_ver);
	PX4_INFO("Active: P=%.2f mbar | P0=%.2f mbar | depth=%.3f m (filt=%.3f m) | T=%.2f C",
		 (double)_last_pressure_mbar,
		 (double)_p0_mbar,
		 (double)_last_depth_raw_m,
		 (double)_last_depth_filt_m,
		 (double)_last_temperature_c);
	PX4_INFO("Model check: 02BA=%.2f mbar (T=%.2f C) | 30BA=%.2f mbar (T=%.2f C)",
		 (double)_last_p_02ba_mbar,
		 (double)_temp_02ba_c,
		 (double)_last_p_30ba_mbar,
		 (double)_temp_30ba_c);
	perf_print_counter(_sample_perf);
	perf_print_counter(_comms_errors);
}

int MS5837::_read_prom()
{
	uint8_t prom_buf[2];
	union {
		uint8_t b[2];
		uint16_t w;
	} cvt;

	px4_usleep(3000);

	uint8_t last_val = 0;
	bool bits_stuck = true;

	for (int i = 0; i < 7; i++) {
		uint8_t cmd = MS5837_PROM_READ + (i * 2);

		/* MS5837 datasheet requires STOP after PROM read command before START+READ */
		if (PX4_OK != transfer(&cmd, 1, nullptr, 0)) {
			return -EIO;
		}

		if (PX4_OK != transfer(nullptr, 0, &prom_buf[0], 2)) {
			return -EIO;
		}

		if (i == 0) {
			last_val = prom_buf[0];
		}

		if ((prom_buf[0] != last_val) || (prom_buf[1] != last_val)) {
			bits_stuck = false;
		}

		cvt.b[0] = prom_buf[1];
		cvt.b[1] = prom_buf[0];
		_prom.c[i] = cvt.w;
	}

	_prom_word0_raw = _prom.c[0];

	return (_crc4(&_prom.c[0]) && !bits_stuck) ? PX4_OK : -EIO;
}

/**
 * MS5837 crc4 cribbed from the datasheet
 */
bool MS5837::_crc4(uint16_t *n_prom)
{
	uint16_t n_rem = 0;
	uint16_t crcRead = n_prom[0] >> 12;
	n_prom[0] = ((n_prom[0]) & 0x0FFF);
	n_prom[7] = 0;

	for (uint8_t i = 0; i < 16; i++) {
		if (i % 2 == 1) {
			n_rem ^= (uint16_t)((n_prom[i >> 1]) & 0x00FF);

		} else {
			n_rem ^= (uint16_t)(n_prom[i >> 1] >> 8);
		}

		for (uint8_t n_bit = 8; n_bit > 0; n_bit--) {
			if (n_rem & 0x8000) {
				n_rem = (n_rem << 1) ^ 0x3000;

			} else {
				n_rem = (n_rem << 1);
			}
		}
	}

	n_rem = ((n_rem >> 12) & 0x000F);

	return (n_rem ^ 0x00) == crcRead;
}
