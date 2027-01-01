/**
 * fault_detector: onboard rotor-failure detection, isolation and root cause for a quadrotor (Task 2b).
 *
 * Torque residual (body FRD), one update per gyro sample:
 *     r = J w_dot + w x (J w) - ( B f_hat - gamma w_z e3 + tau_drag )
 *   w, w_dot      vehicle_angular_velocity.xyz / xyz_derivative (PX4's filtered gyro derivative, IMU_DGYRO_CUTOFF)
 *   f_hat         thrust PX4 commands (actuator_motors -> rotor speed -> k w^2), delayed FD_DELAY gyro samples
 *                 (transport/ESC latency) and through the first-order motor lag: on thrust with FD_TAU_MOT, or, if
 *                 FD_TAU_DN > 0, on rotor speed with FD_TAU_MOT spinning up and FD_TAU_DN spinning down
 *   B (3x4)       torque columns b_i = (-y_i, x_i, km_i): FD_GEOM 1 (default) symmetric quad FD_LX/FD_LY/FD_KM identified
 *                 for the vehicle (task2/identify.py), FD_GEOM 0 CA_ROTORi_PX/PY/KM (the control allocator's numbers)
 *   tau_drag      FD_DRAG (sum_i w_i) (-v_y, v_x, 0), v body velocity: rotor drag acting above the centre of mass
 * If motor i keeps only (1-d) of its thrust,  r = -d f_hat_i b_i.
 * Detection:  |r_xy| > FD_THR + FD_KAPPA |[B (f_cmd - f_hat)]_xy| for FD_PERSIST consecutive samples, once the
 *             vehicle has been airborne for FD_AIR_T (adaptive threshold: the second term is the torque still in flight
 *             through the actuator model, where model timing errors appear).
 * Isolation:  least squares d_i = -(b_i . r) / (f_hat_i |b_i|^2) on the residual averaged over the persistence window,
 *             0 <= d_i <= 1.5, pick the motor with the smallest fit error |r + d_i f_hat_i b_i|.
 * Root cause, over FD_CLS_T after the detection:
 *             intermittent if the fault disappears and comes back (ESC speed or residual),
 *             with ESC RPM (FD_RC_RULE 1): eta = w_esc / w_cmd < 0.35 stop; loss > FD_TOT_LOSS and eta >= FD_PROP_ETA
 *             prop loss; else partial.  (FD_RC_RULE 0, used in the campaigns: eta > 1.05 prop loss.)
 *             IMU only:      mean loss estimate > FD_TOT_LOSS  total loss (stop/prop), else partial.
 * Option FD_MATCH: pass the model torque through the same first-order low-pass PX4 applies to w_dot, so that
 * healthy manoeuvres cancel in r instead of leaving a filter-lag transient.
 */
#pragma once

#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>

#include <drivers/drv_hrt.h>
#include <lib/matrix/matrix/math.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/motor_fault_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>

using namespace time_literals;

class FaultDetector : public ModuleBase<FaultDetector>, public ModuleParams, public px4::WorkItem
{
public:
	FaultDetector();
	~FaultDetector() override = default;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();
	int print_status() override;

private:
	static constexpr int N = 4;          // quadrotor
	static constexpr int MAX_PERSIST = 32;
	static constexpr int MAX_DELAY = 16;

	void Run() override;
	void update_params();
	void reset_to_monitoring();
	int isolate(const matrix::Vector3f &r, float &loss) const;

	uORB::SubscriptionCallbackWorkItem _rate_sub{this, ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _motors_sub{ORB_ID(actuator_motors)};
	uORB::Subscription _esc_sub{ORB_ID(esc_status)};
	uORB::Subscription _cmd_sub{ORB_ID(vehicle_command)};
	uORB::Subscription _land_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _param_sub{ORB_ID(parameter_update)};
	uORB::Subscription _att_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _lpos_sub{ORB_ID(vehicle_local_position)};
	matrix::Quatf _q{1.f, 0.f, 0.f, 0.f};
	matrix::Vector3f _v_ned;
	uORB::Publication<motor_fault_status_s> _status_pub{ORB_ID(motor_fault_status)};

	// model
	matrix::SquareMatrix3f _J;
	matrix::Matrix<float, 3, N> _B;      // torque columns b_i
	float _f_cmd[N] {};                  // thrust commanded by PX4 [N]
	actuator_motors_s _mot_pending{};     // newest command, applied once its timestamp <= the gyro sample's (FD_SYNC)
	bool _mot_have_pending{false};
	float _f_hat[N] {};                  // after the delay and the motor lag
	float _w_hat[N] {};                  // rotor speed model (FD_TAU_DN > 0)
	float _f_buf[MAX_DELAY + 1][N] {};   // command history for FD_DELAY
	int _f_buf_idx{0};
	float _w_esc[N] {};                  // ESC speed [rad/s]
	hrt_abstime _esc_time{0};
	matrix::Vector3f _tau_model_f;       // matched-filter state
	bool _filter_init{false};

	// detector state
	hrt_abstime _last_sample{0};
	bool _landed{true};
	hrt_abstime _air_since{0};
	int _count{0};
	matrix::Vector3f _win_sum;
	motor_fault_status_s _st{};

	// classification accumulators
	float _cls_loss_sum{0.f}, _cls_eta_sum{0.f};
	int _cls_n{0}, _cls_eta_n{0};
	bool _eta_off_seen{false};
	int _toggles{0};
	int _quiet_n{0};                     // consecutive samples with stat < thr/2
	bool _quiet_counted{false};
	hrt_abstime _quiet_since{0};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::FD_EN>) _param_en,
		(ParamFloat<px4::params::FD_THR>) _param_thr,
		(ParamInt<px4::params::FD_PERSIST>) _param_persist,
		(ParamInt<px4::params::FD_MATCH>) _param_match,
		(ParamFloat<px4::params::FD_TAU_MOT>) _param_tau,
		(ParamFloat<px4::params::FD_TAU_DN>) _param_tau_dn,
		(ParamInt<px4::params::FD_DELAY>) _param_delay,
		(ParamFloat<px4::params::FD_KAPPA>) _param_kappa,
		(ParamFloat<px4::params::FD_AIR_T>) _param_air_t,
		(ParamFloat<px4::params::FD_KF>) _param_kf,
		(ParamFloat<px4::params::FD_WMIN>) _param_wmin,
		(ParamFloat<px4::params::FD_WMAX>) _param_wmax,
		(ParamFloat<px4::params::FD_IXX>) _param_ixx,
		(ParamFloat<px4::params::FD_IYY>) _param_iyy,
		(ParamFloat<px4::params::FD_IZZ>) _param_izz,
		(ParamFloat<px4::params::FD_IXZ>) _param_ixz,
		(ParamFloat<px4::params::FD_GAMMA>) _param_gamma,
		(ParamFloat<px4::params::FD_DRAG>) _param_drag,
		(ParamInt<px4::params::FD_GEOM>) _param_geom,
		(ParamFloat<px4::params::FD_LX>) _param_lx,
		(ParamFloat<px4::params::FD_LY>) _param_ly,
		(ParamFloat<px4::params::FD_KM>) _param_km,
		(ParamFloat<px4::params::FD_CLS_T>) _param_cls_t,
		(ParamFloat<px4::params::FD_TOT_LOSS>) _param_tot_loss,
		(ParamInt<px4::params::FD_RPM_EN>) _param_rpm_en,
		(ParamInt<px4::params::FD_RC_RULE>) _param_rc_rule,
		(ParamInt<px4::params::FD_SYNC>) _param_sync,
		(ParamFloat<px4::params::FD_PROP_ETA>) _param_prop_eta,
		(ParamFloat<px4::params::FD_REARM_T>) _param_rearm_t,
		(ParamFloat<px4::params::IMU_DGYRO_CUTOFF>) _param_dgyro_cutoff
	)
};
