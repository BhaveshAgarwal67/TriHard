/**
 * fault_detector: see FaultDetector.hpp for the maths.  Written for Task 2 (PX4 v1.17 external module);
 * structure follows src/examples/work_item (PX4, BSD-3) and the algorithm is task1/detector.py.
 */
#include "FaultDetector.hpp"

#include <lib/parameters/param.h>
#include <px4_platform_common/log.h>

#include <string.h>

#ifdef __PX4_POSIX
#include <chrono>
#endif

using matrix::Vector3f;

static constexpr uint16_t MAV_CMD_USER_1 = 31010;   // injection marker written by task2/run_trial.py

FaultDetector::FaultDetector() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
	update_params();
	reset_to_monitoring();
	_st.t_inject = 0;
	_st.inj_motor = -1;
	_st.latency_ms = -1.f;
	_st.n_alarms = 0;
}

bool FaultDetector::init()
{
	if (!_rate_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void FaultDetector::update_params()
{
	updateParams();
	_J.setZero();
	_J(0, 0) = _param_ixx.get();
	_J(1, 1) = _param_iyy.get();
	_J(2, 2) = _param_izz.get();
	_J(0, 2) = _J(2, 0) = _param_ixz.get();

	// PX4 quad-x order: rotor i at (sx_i lx, sy_i ly), spin sk_i
	static constexpr float SX[N] {1.f, -1.f, 1.f, -1.f}, SY[N] {1.f, -1.f, -1.f, 1.f}, SK[N] {1.f, 1.f, -1.f, -1.f};

	for (int i = 0; i < N; i++) {
		if (_param_geom.get() == 1) {
			_B(0, i) = -SY[i] * _param_ly.get();
			_B(1, i) = SX[i] * _param_lx.get();
			_B(2, i) = SK[i] * _param_km.get();
			continue;
		}

		char name[20];
		float px = 0.f, py = 0.f, km = 0.f;
		snprintf(name, sizeof(name), "CA_ROTOR%d_PX", i);
		param_get(param_find(name), &px);
		snprintf(name, sizeof(name), "CA_ROTOR%d_PY", i);
		param_get(param_find(name), &py);
		snprintf(name, sizeof(name), "CA_ROTOR%d_KM", i);
		param_get(param_find(name), &km);
		// thrust f along -z_FRD at (px, py):  torque = f (p x (0,0,-1)) + km f (0,0,1) = f (-py, px, km)
		_B(0, i) = -py;
		_B(1, i) = px;
		_B(2, i) = km;
	}
}

void FaultDetector::reset_to_monitoring()
{
	_st.state = motor_fault_status_s::STATE_MONITORING;
	_st.motor = -1;
	_st.loss_est = 0.f;
	_st.rpm_ratio = -1.f;
	_st.fault_type = motor_fault_status_s::FAULT_NONE;
	_st.t_detect = 0;
	_st.t_classify = 0;
	_count = 0;
	_win_sum.setZero();
	_cls_loss_sum = _cls_eta_sum = 0.f;
	_cls_n = _cls_eta_n = 0;
	_eta_off_seen = false;
	_toggles = 0;
	_quiet_n = 0;
	_quiet_counted = false;
	_quiet_since = 0;
}

int FaultDetector::isolate(const Vector3f &r, float &loss) const
{
	int best = -1;
	float best_err = INFINITY;

	for (int i = 0; i < N; i++) {
		const Vector3f b = _B.col(i);
		const float fi = fmaxf(_f_hat[i], 0.05f);
		const float d = math::constrain(-(b.dot(r)) / (fi * b.dot(b)), 0.f, 1.5f);
		const float err = (r + b * (d * fi)).norm();

		if (err < best_err) {
			best_err = err;
			best = i;
			loss = d;
		}
	}

	return best;
}

void FaultDetector::Run()
{
	if (should_exit()) {
		_rate_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

#ifdef __PX4_POSIX
	const auto wall0 = std::chrono::steady_clock::now();   // hrt is simulation time under lockstep
#endif

	if (_param_sub.updated()) {
		parameter_update_s pu;
		_param_sub.copy(&pu);
		update_params();
	}

	vehicle_angular_velocity_s av;

	if (!_rate_sub.update(&av)) {
		return;
	}

	// Use the motor command that was published no later than this gyro sample. The control allocator runs on another
	// work queue, so without this the module sometimes saw the command computed *from* this very gyro sample and
	// sometimes the previous one (a race that made onboard results nondeterministic and differ from the replay).
	if (_motors_sub.update(&_mot_pending)) {
		_mot_have_pending = true;
	}

	if (_mot_have_pending && (!_param_sync.get() || _mot_pending.timestamp <= av.timestamp)) {
		_mot_have_pending = false;
		const actuator_motors_s &mot = _mot_pending;

		for (int i = 0; i < N; i++) {
			const float u = PX4_ISFINITE(mot.control[i]) ? math::constrain(mot.control[i], 0.f, 1.f) : 0.f;
			const float w = _param_wmin.get() + u * (_param_wmax.get() - _param_wmin.get());
			_f_cmd[i] = PX4_ISFINITE(mot.control[i]) ? _param_kf.get() * w * w : 0.f;
		}
	}

	esc_status_s esc;

	if (_esc_sub.update(&esc)) {
		for (int i = 0; i < N && i < esc.esc_count; i++) {
			_w_esc[i] = (float)esc.esc[i].esc_rpm;   // gz bridge: rad/s (hardware: convert eRPM with pole count)
		}

		_esc_time = esc.timestamp;
	}

	vehicle_command_s cmd;

	while (_cmd_sub.update(&cmd)) {
		if (cmd.command == MAV_CMD_USER_1 && (int)cmd.param1 == 1) {
			_st.t_inject = cmd.timestamp;
			_st.inj_motor = (int8_t)cmd.param2;
			_st.inj_type = (uint8_t)cmd.param3;
		}
	}

	if (_att_sub.updated()) {
		vehicle_attitude_s att;
		_att_sub.copy(&att);
		_q = matrix::Quatf(att.q);
	}

	if (_lpos_sub.updated()) {
		vehicle_local_position_s lpos;
		_lpos_sub.copy(&lpos);

		if (lpos.v_xy_valid && lpos.v_z_valid) {
			_v_ned = Vector3f(lpos.vx, lpos.vy, lpos.vz);
		}
	}

	vehicle_land_detected_s land;

	if (_land_sub.update(&land)) {
		if (land.landed) {
			_air_since = 0;

		} else if (_landed) {
			_air_since = av.timestamp_sample;   // just took off
		}

		_landed = land.landed;
	}

	const float dt = (_last_sample > 0) ? math::constrain((av.timestamp_sample - _last_sample) * 1e-6f, 1e-4f, 0.02f) : 0.004f;
	_last_sample = av.timestamp_sample;

	// actuator model: pure delay of FD_DELAY gyro samples, then first-order lag
	_f_buf_idx = (_f_buf_idx + 1) % (MAX_DELAY + 1);
	memcpy(_f_buf[_f_buf_idx], _f_cmd, sizeof(_f_cmd));
	const int delay = math::constrain((int)_param_delay.get(), 0, MAX_DELAY);
	const float *f_del = _f_buf[(_f_buf_idx - delay + MAX_DELAY + 1) % (MAX_DELAY + 1)];
	if (_param_tau_dn.get() > 0.f) {
		// rotor speed lag, faster spin-up (FD_TAU_MOT) than spin-down (FD_TAU_DN), thrust = KF w^2
		for (int i = 0; i < N; i++) {
			const float w_t = sqrtf(fmaxf(f_del[i], 0.f) / _param_kf.get());
			const float tau = (w_t > _w_hat[i]) ? _param_tau.get() : _param_tau_dn.get();
			_w_hat[i] += dt / (tau + dt) * (w_t - _w_hat[i]);
			_f_hat[i] = _param_kf.get() * _w_hat[i] * _w_hat[i];
		}

	} else {
		// thrust lag, one time constant FD_TAU_MOT
		const float a = dt / (_param_tau.get() + dt);

		for (int i = 0; i < N; i++) {
			_f_hat[i] += a * (f_del[i] - _f_hat[i]);
		}
	}

	const Vector3f w(av.xyz);
	const Vector3f wdot(av.xyz_derivative);
	const matrix::Vector<float, N> f(_f_hat);
	Vector3f tau_model = _B * f - w.cross(_J * w);       // everything except J w_dot
	tau_model(2) -= _param_gamma.get() * w(2);

	if (_param_drag.get() > 0.f) {   // rotor drag moment: in-plane drag on each rotor, acting above the centre of mass
		const Vector3f v_b = _q.rotateVectorInverse(_v_ned);
		float sum_w = 0.f;

		for (int i = 0; i < N; i++) {
			sum_w += sqrtf(fmaxf(_f_hat[i], 0.f) / _param_kf.get());
		}

		tau_model(0) -= _param_drag.get() * sum_w * v_b(1);
		tau_model(1) += _param_drag.get() * sum_w * v_b(0);
	}

	if (_param_match.get()) {   // same first-order low-pass as PX4's w_dot (VehicleAngularVelocity, IMU_DGYRO_CUTOFF)
		const float tau_f = 1.f / (2.f * M_PI_F * fmaxf(_param_dgyro_cutoff.get(), 1.f));
		const float al = dt / (tau_f + dt);

		if (!_filter_init) {
			_tau_model_f = tau_model;
			_filter_init = true;
		}

		_tau_model_f += (tau_model - _tau_model_f) * al;
		tau_model = _tau_model_f;
	}

	const Vector3f r = _J * wdot - tau_model;
	const float stat = Vector3f(r(0), r(1), 0.f).norm();
	// adaptive threshold: FD_THR + FD_KAPPA |[B (f_cmd(k-D) - f_hat)]_xy|, the torque still in flight through the
	// actuator model (where a timing error in the model shows up in r); the quiet test for re-arm/toggles uses FD_THR
	Vector3f tau_if;

	for (int i = 0; i < N; i++) {
		tau_if += Vector3f(_B.col(i)) * (f_del[i] - _f_hat[i]);
	}

	const float thr0 = _param_thr.get();
	const float thr = thr0 + _param_kappa.get() * Vector3f(tau_if(0), tau_if(1), 0.f).norm();
	// airborne for FD_AIR_T: right after "takeoff detected" the vehicle is often still in ground contact (spool-up),
	// and ground reaction torques are not in the free-body model
	const bool active = _param_en.get() && !_landed && _air_since > 0
			    && av.timestamp_sample - _air_since >= (hrt_abstime)(_param_air_t.get() * 1e6f);

	if (!active) {
		if (_st.state != motor_fault_status_s::STATE_MONITORING) {
			reset_to_monitoring();
		}

		_count = 0;
		_win_sum.setZero();

	} else if (_st.state == motor_fault_status_s::STATE_MONITORING) {
		if (stat > thr) {
			_count++;
			_win_sum += r;

		} else {
			_count = 0;
			_win_sum.setZero();
		}

		if (_count >= math::constrain((int)_param_persist.get(), 1, MAX_PERSIST)) {
			float loss = 0.f;
			const int m = isolate(_win_sum / (float)_count, loss);
			_st.state = motor_fault_status_s::STATE_DETECTED;
			_st.motor = (int8_t)(m + 1);
			_st.loss_est = loss;
			_st.t_detect = av.timestamp_sample;
			_st.n_alarms++;
			_st.latency_ms = (_st.t_inject > 0 && _st.t_inject < _st.t_detect) ? (_st.t_detect - _st.t_inject) * 1e-3f : -1.f;
			PX4_WARN("rotor fault: motor %d, loss %.0f%%, latency %.1f ms", _st.motor, (double)(loss * 100.f),
				 (double)_st.latency_ms);
		}

	} else {
		const int i = _st.motor - 1;
		const Vector3f b = _B.col(i);
		const float fi = fmaxf(_f_hat[i], 0.05f);

		// fault gone (residual quiet for >= 20 ms) -> one toggle; re-arm after FD_REARM_T of quiet
		if (stat < 0.5f * thr0) {
			if (_quiet_n++ == 0) {
				_quiet_since = av.timestamp_sample;
			}

			if (!_quiet_counted && av.timestamp_sample - _quiet_since > 20_ms) {
				_toggles++;
				_quiet_counted = true;
			}

			if (av.timestamp_sample - _quiet_since > (hrt_abstime)(_param_rearm_t.get() * 1e6f)) {
				reset_to_monitoring();
			}

		} else {
			_quiet_n = 0;
			_quiet_counted = false;
		}

		if (_st.state == motor_fault_status_s::STATE_DETECTED) {
			_cls_loss_sum += math::constrain(-(b.dot(r)) / (fi * b.dot(b)), 0.f, 1.5f);
			_cls_n++;

			const bool esc_ok = _param_rpm_en.get() && _esc_time > 0 && av.timestamp_sample - _esc_time < 100_ms;

			if (esc_ok) {
				const float w_cmd = sqrtf(fmaxf(_f_hat[i], 0.f) / _param_kf.get());   // lagged commanded speed

				if (w_cmd > 50.f) {
					const float eta = _w_esc[i] / w_cmd;
					_cls_eta_sum += eta;
					_cls_eta_n++;

					if (eta < 0.35f) {
						_eta_off_seen = true;

					} else if (eta > 0.7f && _eta_off_seen) {
						_toggles++;
						_eta_off_seen = false;
					}
				}
			}

			if (av.timestamp_sample - _st.t_detect > (hrt_abstime)(_param_cls_t.get() * 1e6f)) {
				_st.loss_est = _cls_loss_sum / (float)math::max(_cls_n, 1);
				_st.rpm_ratio = _cls_eta_n > 0 ? _cls_eta_sum / (float)_cls_eta_n : -1.f;

				if (_toggles > 0) {
					_st.fault_type = motor_fault_status_s::FAULT_INTERMITTENT;

				} else if (_cls_eta_n > 0 && _param_rc_rule.get() == 1) {
					// IMU says how much thrust is gone, ESC says whether the motor still turns
					// (does not rely on how much an unloaded motor over-speeds)
					_st.fault_type = _st.rpm_ratio < 0.35f ? motor_fault_status_s::FAULT_STOP
							 : (_st.loss_est > _param_tot_loss.get() && _st.rpm_ratio >= _param_prop_eta.get())
							 ? motor_fault_status_s::FAULT_PROP_LOSS : motor_fault_status_s::FAULT_PARTIAL;

				} else if (_cls_eta_n > 0) {   // rule 0 (used in the Task 2 campaigns): prop loss = over-speed
					_st.fault_type = _st.rpm_ratio < 0.35f ? motor_fault_status_s::FAULT_STOP
							 : _st.rpm_ratio > 1.05f ? motor_fault_status_s::FAULT_PROP_LOSS
							 : motor_fault_status_s::FAULT_PARTIAL;

				} else {
					_st.fault_type = _st.loss_est > _param_tot_loss.get() ? motor_fault_status_s::FAULT_TOTAL_IMU_ONLY
							 : motor_fault_status_s::FAULT_PARTIAL;
				}

				_st.state = motor_fault_status_s::STATE_CLASSIFIED;
				_st.t_classify = av.timestamp_sample;
				static const char *names[] = {"none", "stop", "prop loss", "partial", "intermittent", "total (IMU only)"};
				PX4_WARN("root cause motor %d: %s (loss %.2f, rpm ratio %.2f, toggles %d)", _st.motor,
					 names[_st.fault_type], (double)_st.loss_est, (double)_st.rpm_ratio, _toggles);
			}
		}
	}

	_st.timestamp_sample = av.timestamp_sample;
	r.copyTo(_st.residual);
	_st.stat = stat;
#ifdef __PX4_POSIX
	_st.compute_us = std::chrono::duration<float, std::micro>(std::chrono::steady_clock::now() - wall0).count();
#else
	_st.compute_us = -1.f;
#endif
	_st.timestamp = hrt_absolute_time();
	_status_pub.publish(_st);
}

int FaultDetector::task_spawn(int argc, char *argv[])
{
	FaultDetector *instance = new FaultDetector();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;
	return PX4_ERROR;
}

int FaultDetector::print_status()
{
	PX4_INFO("state %d motor %d type %d alarms %d, B =", _st.state, _st.motor, _st.fault_type, _st.n_alarms);
	_B.print();
	return 0;
}

int FaultDetector::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int FaultDetector::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Rotor-failure detection, isolation and root cause from the gyro (torque residual) plus optional ESC RPM.
Publishes motor_fault_status at the gyro rate.
)DESCR_STR");
	PRINT_MODULE_USAGE_NAME("fault_detector", "estimator");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int fault_detector_main(int argc, char *argv[])
{
	return FaultDetector::main(argc, argv);
}
