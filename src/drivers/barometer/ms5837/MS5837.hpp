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

#pragma once

#include <drivers/device/device.h>
#include <drivers/device/i2c.h>
#include <lib/perf/perf_counter.h>
#include <parameters/param.h>
#include <px4_platform_common/i2c_spi_buses.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <systemlib/err.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/cross_media_depth.h>
#include <uORB/topics/debug_vect.h>
#include <uORB/topics/parameter_update.h>

#include "ms5837_registers.h"

/* helper macro for handling report buffer indices */
#define INCREMENT(_x, _lim)	do { __typeof__(_x) _tmp = _x+1; if (_tmp >= _lim) _tmp = 0; _x = _tmp; } while(0)

class MS5837 : public device::I2C, public I2CSPIDriver<MS5837>
{
public:
	MS5837(const I2CSPIDriverConfig &config);
	~MS5837() override;

	static void		print_usage();

	int			init();

	/**
	 * Perform a poll cycle; collect from the previous measurement
	 * and start a new one.
	 */
	void			RunImpl();
	void			print_status() override;
	int			read(unsigned offset, void *data, unsigned count) override;

private:
	static constexpr uint8_t P0_CALIB_SAMPLES = 20;
	static constexpr float FRESHWATER_MBAR_PER_M = 97.89f; // 998.2 kg/m^3 * 9.80665 m/s^2 / 100 Pa/mbar
	static constexpr float DEPTH_LPF_ALPHA = 0.2f;
	static constexpr hrt_abstime DEBUG_PUB_INTERVAL_US = 100000; // 10 Hz for QGC MAVLink Inspector

	static constexpr int64_t sq64(int64_t x) { return x * x; }

	int			probe() override;
	void			_update_params(bool force = false);
	void			_reset_baseline();

	// Isolated uORB publication: never writes to sensor_baro / EKF2
	uORB::Publication<cross_media_depth_s> _cross_media_depth_pub{ORB_ID(cross_media_depth)};
	uORB::Publication<debug_vect_s> _debug_vect_pub{ORB_ID(debug_vect)};
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};

	param_t			_param_type_handle{PARAM_INVALID};
	uint8_t			_sensor_type{0}; // 0 = 02BA, 1 = 30BA

	ms5837::prom_u		_prom{};
	uint16_t		_prom_word0_raw{0};

	bool			_collect_phase{false};
	unsigned		_measure_phase{0};

	/* intermediate temperature-compensated values for both 02BA and 30BA */
	int64_t			_off_02ba{0};
	int64_t			_sens_02ba{0};
	float			_temp_02ba_c{NAN};

	int64_t			_off_30ba{0};
	int64_t			_sens_30ba{0};
	float			_temp_30ba_c{NAN};

	/* latest readings for status inspection and model identification */
	float			_last_p_02ba_mbar{NAN};
	float			_last_p_30ba_mbar{NAN};
	float			_last_pressure_mbar{NAN};
	float			_last_temperature_c{NAN};
	float			_last_depth_raw_m{0.0f};
	float			_last_depth_filt_m{0.0f};

	/* startup surface atmospheric pressure auto-zeroing */
	float			_p0_mbar{NAN};
	double			_p0_accum{0.0};
	uint8_t			_p0_samples{0};
	bool			_filt_init{false};

	hrt_abstime		_last_debug_pub{0};

	perf_counter_t		_sample_perf;
	perf_counter_t		_measure_perf;
	perf_counter_t		_comms_errors;

	void			_start();
	int			_measure();
	int			_collect();
	int			_probe_address(uint8_t address);
	int			_reset();
	int			_read_prom();
	bool			_crc4(uint16_t *n_prom);
};
