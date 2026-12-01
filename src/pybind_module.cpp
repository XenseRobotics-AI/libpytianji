#include "native_controller.hpp"
#include "pink_ik.hpp"
#ifdef LIBPYTIANJI_WITH_ROBOGUARD
#include <xense_roboguard/guard.hpp>
#endif

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>
#include <stdexcept>
#include <string>

namespace py = pybind11;
using namespace libpytianji;

namespace {

template <typename T, std::size_t N>
std::array<T, N> toArray(const py::handle &value, const char *name) {
  if (value.is_none()) {
    throw std::invalid_argument(std::string(name) + " cannot be None");
  }
  const auto sequence = py::reinterpret_borrow<py::sequence>(value);
  if (sequence.size() != static_cast<py::ssize_t>(N)) {
    throw std::invalid_argument(std::string(name) + " must contain " +
                                std::to_string(N) + " values");
  }
  std::array<T, N> result{};
  for (std::size_t index = 0; index < N; ++index) {
    result[index] = py::cast<T>(sequence[index]);
  }
  return result;
}

Pose toPose(const py::handle &value, const char *name) {
  return toArray<double, kPoseElements>(value, name);
}

ArmVector toArm(const py::handle &value, const char *name) {
  return toArray<double, kArmDof>(value, name);
}

std::array<double, 3> toVec3(const py::handle &value, const char *name) {
  return toArray<double, 3>(value, name);
}

std::array<bool, 2> toMask(const py::handle &value) {
  if (value.is_none()) {
    return {true, true};
  }
  return toArray<bool, 2>(value, "active_mask");
}

#ifdef LIBPYTIANJI_WITH_ROBOGUARD
std::shared_ptr<xense_roboguard::Guard> nativeStationGuard(const py::object &station) {
  // RoboGuard's Python wheel may use a different pybind11 ABI. Copy the
  // pinned StationCollision constructor arguments once rather than exchanging
  // extension-owned pointers or acquiring the GIL during a command tick.
  using namespace xense_roboguard;
  auto collision = station.attr("collision");
  auto args = collision.attr("_native_args").cast<py::tuple>();
  if (args.size() != 8 || !args[7].is_none())
    throw std::invalid_argument("Tianji needs a static RoboGuard station without test plates");
  auto urdf = station.attr("urdf");
  auto digest = py::module_::import("hashlib").attr("sha256")(urdf.attr("read_bytes")()).attr("hexdigest")();
  if (!digest.equal(collision.attr("profile")["urdf_sha256"]))
    throw std::invalid_argument("Tianji collision profile no longer matches the assembly URDF");
  std::vector<CollisionShape> shapes;
  for (auto source : args[1]) {
    CollisionShape shape;
    shape.frame = source.attr("frame").cast<std::string>();
    shape.type = source.attr("type").cast<int>();
    shape.xyz = source.attr("xyz").cast<decltype(shape.xyz)>();
    shape.rpy = source.attr("rpy").cast<decltype(shape.rpy)>();
    shape.size = source.attr("size").cast<decltype(shape.size)>();
    shape.radius = source.attr("radius").cast<double>();
    shape.length = source.attr("length").cast<double>();
    shape.vertices = source.attr("vertices").cast<decltype(shape.vertices)>();
    shape.faces = source.attr("faces").cast<decltype(shape.faces)>();
    shapes.push_back(std::move(shape));
  }
  auto path = py::str(urdf).cast<std::string>();
  auto scene = std::make_shared<StationCollisionModel>(
      path, std::move(shapes), args[2].cast<std::vector<std::array<int, 2>>>(),
      args[3].cast<std::vector<double>>(), args[4].cast<double>(), args[5].cast<double>(),
      args[6].cast<double>());
  std::vector<ArmSpec> arms;
  for (auto declared : station.attr("arms")) {
    auto spec = declared.attr("spec")();
    ArmSpec arm;
    arm.name = spec.attr("name").cast<std::string>();
    arm.joints = spec.attr("joints").cast<decltype(arm.joints)>();
    arm.root_frame = spec.attr("root_frame").cast<std::string>();
    arm.tool_frame = spec.attr("tool_frame").cast<std::string>();
    arm.tool = spec.attr("tool").cast<decltype(arm.tool)>();
    arms.push_back(std::move(arm));
  }
  auto defaults = station.attr("guard").attr("defaults")().cast<std::vector<double>>();
  return std::make_shared<Guard>(std::move(scene), path, defaults, arms);
}
#endif

py::dict stateToDict(const TianjiState &state) {
  py::dict result;
  result["q"] = state.q;
  result["dq"] = state.dq;
  result["last_command_q"] = state.last_command_q;
  result["tcp_left"] = state.tcp_left;
  result["tcp_right"] = state.tcp_right;
  result["timestamp_ns"] = state.timestamp_ns;
  result["clock_domain"] = "tianji_native_steady";
  result["source_timestamp_ns"] = py::none(); // SDK publishes serials, no capture clock
  result["source_clock_domain"] = py::none();
  result["feedback_sequence"] = state.feedback_sequence;
  result["arm_sequence"] = state.arm_sequence;
  result["sdk_frame_serial"] = state.sdk_frame_serial;
  result["host_arrival_ns"] = state.host_arrival_ns;
  result["host_arrival_semantics"] = "first_native_observation_of_sdk_serial";
  result["read_timestamp_ns"] = state.read_timestamp_ns;
  result["command_sequence"] = state.command_sequence;
  result["command_target_sequence"] = state.command_target_sequence;
  result["command_arm_target_sequence"] = state.command_arm_target_sequence;
  result["command_timestamp_ns"] = state.command_timestamp_ns;
  result["planned_tcp_left"] = state.planned_tcp_left;
  result["planned_tcp_right"] = state.planned_tcp_right;
  result["fault_code"] = state.fault_code;
  result["valid"] = state.valid;
  return result;
}

py::dict statusToDict(const TianjiStatus &status) {
  py::dict result;
  result["clock_domain"] = "tianji_native_steady";
  result["mode"] = NativeTianjiController::modeName(status.mode);
  result["target_sequence"] = status.target_sequence;
  result["consumed_sequence"] = status.consumed_sequence;
  result["trajectory_sequence"] = status.trajectory_sequence;
  result["trajectory_done_sequence"] = status.trajectory_done_sequence;
  result["trajectory_at_target"] = status.trajectory_at_target;
  result["trajectory_settled"] = status.trajectory_settled;
  result["ik_success_count"] = status.ik_success_count;
  result["ik_failure_count"] = status.ik_failure_count;
  result["command_timeout_count"] = status.command_timeout_count;
  result["scheduler_warning_count"] = status.scheduler_warning_count;
  result["target_age_ns"] = status.target_age_ns;
  result["last_ik_status"] = status.last_ik_status;
  result["fault_code"] = status.fault_code;
  result["timestamp_ns"] = status.timestamp_ns;
  result["planner_hz"] = status.planner_hz;
  result["io_hz"] = status.io_hz;
  result["command_period_ms"] = status.command_period_ms;
  result["running"] = status.running;
  result["trajectory_active"] = status.trajectory_active;
  result["scheduler_degraded"] = status.scheduler_degraded;
  result["command_timed_out"] = status.command_timed_out;
  result["feedback_ready"] = status.feedback_ready;
  result["command_ready"] = status.command_ready;
  result["collision_hold_count"] = status.collision.generation;
  result["collision_pair_index"] = status.collision.pair_index;
  result["collision_accepted_q"] = status.collision.accepted_q;
  result["collision_clearance_m"] = status.collision.clearance_m;
  result["collision_latched"] = status.collision_latched;
  result["collision_failed_trajectory_sequence"] = status.collision_failed_trajectory_sequence;
  result["diagnostic_dropped"] = status.diagnostic_dropped;
  result["fault_message"] = std::string(status.fault_message.data());
  return result;
}

py::dict targetToDict(const RecordingTarget &target) {
  static const char *reasons[] = {"startup_anchor", "target", "held", "enable_anchor",
      "watchdog_hold", "ik_rejected", "cancelled", "trajectory", "collision_hold"};
  py::dict result;
  result["tcp_left"] = target.pose[0];
  result["tcp_right"] = target.pose[1];
  result["reason"] = py::make_tuple(reasons[static_cast<int>(target.reason[0])],
                                    reasons[static_cast<int>(target.reason[1])]);
  result["target_sequence"] = target.target_sequence;
  result["arm_target_sequence"] = target.arm_target_sequence;
  result["resolved_sequence"] = target.resolved_sequence;
  result["release_sequence"] = target.release_sequence;
  result["arrival_ns"] = target.arrival_ns;
  result["active_mask"] = target.active;
  result["feedback_sequence"] = target.feedback_sequence;
  result["timestamp_ns"] = target.timestamp_ns;
  result["clock_domain"] = "tianji_native_steady";
  result["valid"] = target.valid;
  return result;
}

py::dict eventToDict(const RecordingEvent &event) {
  static const char *names[] = {"target_submit", "target_consume", "planner_command",
      "sdk_enqueue", "sdk_slot_released", "feedback", "trajectory_submit",
      "trajectory_completed", "fault", "io_safety_hold", "diagnostic_loss", "trajectory_precision", "collision_hold"};
  py::dict result;
  result["stream"] = "tianji_native";
  result["event"] = names[static_cast<int>(event.kind)];
  result["clock_domain"] = "tianji_native_steady";
  result["timestamp_ns"] = event.timestamp_ns;
  result["sequence"] = event.sequence;
  result["simulated"] = event.simulated;
  if (event.kind == EventKind::Loss) {
    result["dropped_total"] = event.target_sequence;
    result["dropped_since_drain"] = event.command_sequence;
    result["valid"] = false;
    return result;
  }
  result["end_timestamp_ns"] = event.end_timestamp_ns;
  result["target_sequence"] = event.target_sequence;
  result["arm_target_sequence"] = event.arm_target_sequence;
  result["command_sequence"] = event.command_sequence;
  result["feedback_sequence"] = event.feedback_sequence;
  result["trajectory_sequence"] = event.trajectory_sequence;
  result["status"] = event.status;
  result["hold"] = event.hold;
  if (event.kind == EventKind::CollisionHold) {
    result["candidate_q"] = event.target_q;
    result["pair_index"] = event.status;
  }
  if (event.kind == EventKind::Feedback) {
    result["read_start_timestamp_ns"] = event.read_start_timestamp_ns;
    result["sdk_frame_serial"] = event.sdk_frame_serial;
    result["host_arrival_ns"] = event.host_arrival_ns;
    result["host_arrival_semantics"] = "first_native_observation_of_sdk_serial";
    result["source_timestamp_ns"] = py::none();
    result["source_clock_domain"] = py::none();
    result["dq"] = event.dq;
  }
  if (event.kind == EventKind::TrajectoryCompleted || event.kind == EventKind::TrajectoryPrecision) {
    result["completed"] = event.kind == EventKind::TrajectoryCompleted;
    result["at_target"] = event.at_target;
    result["settled"] = event.settled;
    result["feedback_valid"] = event.feedback_valid;
    result["host_arrival_ns"] = event.host_arrival_ns;
    result["target_q"] = event.target_q;
    result["dq"] = event.dq;
  }
  if (event.kind == EventKind::TargetSubmit || event.kind == EventKind::TargetConsume) {
    result["update_mask"] = event.update_mask;
    result["active_mask"] = event.active_mask;
    result["target_arrival_ns"] = event.target_arrival_ns;
    result["release_sequence"] = event.release_sequence;
    result["tcp_left"] = event.pose[0];
    result["tcp_right"] = event.pose[1];
  } else {
    result["q"] = event.q;
  }
  if (event.kind == EventKind::SDKEnqueue || event.kind == EventKind::SDKSlotReleased) {
    result["wire_send_timestamp_ns"] = py::none();
    result["send_semantics"] = event.simulated ? "simulated_command" :
        event.kind == EventKind::SDKEnqueue ? "OnSetSend_accepted_pending_buffer" :
                                             "OnClearSet_observed_slot_available";
  }
  return result;
}

} // namespace

PYBIND11_MODULE(_native, module) {
  module.doc() =
      "Native Tianji planner/I/O backend. Vendor units stay inside C++.";
  // Increment when the Python adapter's safety/hand-off contract changes.
  // Refusing an older wheel is preferable to silently mixing a new adapter
  // with a native binary that can still accept stale enable-edge targets.
  // Version 6 replaces the vendor analytical IK/FK calls in the planner with
  // the native Pink/Pinocchio backend.  Refuse an older wheel rather than
  // silently running the old branch-selecting solver on a new adapter.
  // Version 7 makes tool_kine the shared SDK and Pink TCP definition.
  // Version 8 separates measured FK, effective targets, and trace provenance.
  module.attr("API_VERSION") = 9;
  module.attr("IK_BACKEND") = PinkIKModel::backendName();
  py::register_exception<RecordingTargetUnavailableError>(
      module, "RecordingTargetUnavailableError", PyExc_RuntimeError);

  // Deterministic, hardware-free validation of the exact planner settling gate.
  py::class_<FeedbackSettling>(module, "FeedbackSettling")
      .def(py::init<>())
      .def_readwrite("position_tolerance", &FeedbackSettling::position_tolerance)
      .def_readwrite("velocity_tolerance", &FeedbackSettling::velocity_tolerance)
      .def_readwrite("duration_ns", &FeedbackSettling::duration_ns)
      .def_readwrite("max_age_ns", &FeedbackSettling::max_age_ns)
      .def_readwrite("min_samples", &FeedbackSettling::min_samples)
      .def("reset", &FeedbackSettling::reset)
      .def("update", &FeedbackSettling::update);

  // Hardware-free diagnostics for the exact native model used by the
  // planner.  Keeping a hardware-free FK/IK validation surface makes it
  // possible to verify a wheel after installation without opening a Tianji
  // socket.
  py::class_<PinkIKModel>(module, "PinkIKModel")
      .def(py::init<>())
      .def(py::init(
               [](const py::handle &left_tool_kine,
                  const py::handle &right_tool_kine) {
                 return new PinkIKModel(
                     toArray<double, 6>(left_tool_kine, "left_tool_kine"),
                     toArray<double, 6>(right_tool_kine, "right_tool_kine"));
               }),
           py::arg("left_tool_kine"), py::arg("right_tool_kine"))
      .def_static("backend_name", &PinkIKModel::backendName)
      .def("forward_kinematics",
           [](const PinkIKModel &model, std::size_t arm,
              const py::handle &q) {
             return model.forwardKinematics(arm, toArm(q, "q"));
           },
           py::arg("arm"), py::arg("q"))
      .def("solve",
           [](const PinkIKModel &model, std::size_t arm,
              const py::handle &target, const py::handle &reference,
              const py::handle &max_step_rad) {
             PinkArmVector solution{};
             PinkIKDiagnostics diagnostics{};
             const bool ok = model.solve(
                 arm, toPose(target, "target"), toArm(reference, "reference"),
                 toArm(max_step_rad, "max_step_rad"), solution, diagnostics);
             py::dict result;
             result["q"] = solution;
             result["success"] = ok;
             result["iterations"] = diagnostics.iterations;
             result["position_error"] = diagnostics.position_error;
             result["orientation_error"] = diagnostics.orientation_error;
             return result;
           },
           py::arg("arm"), py::arg("target"), py::arg("reference"),
           py::arg("max_step_rad"));

  py::enum_<ControllerMode>(module, "ControllerMode")
      .value("STOPPED", ControllerMode::Stopped)
      .value("STARTING", ControllerMode::Starting)
      .value("STREAMING", ControllerMode::Streaming)
      .value("HOME", ControllerMode::Home)
      .value("HOLD", ControllerMode::Hold)
      .value("FAULT", ControllerMode::Fault)
      .export_values();

  py::class_<TianjiState>(module, "TianjiState")
      .def_readonly("q", &TianjiState::q)
      .def_readonly("dq", &TianjiState::dq)
      .def_readonly("last_command_q", &TianjiState::last_command_q)
      .def_readonly("tcp_left", &TianjiState::tcp_left)
      .def_readonly("tcp_right", &TianjiState::tcp_right)
      .def_readonly("timestamp_ns", &TianjiState::timestamp_ns)
      .def_readonly("feedback_sequence", &TianjiState::feedback_sequence)
      .def_readonly("arm_sequence", &TianjiState::arm_sequence)
      .def_readonly("sdk_frame_serial", &TianjiState::sdk_frame_serial)
      .def_readonly("host_arrival_ns", &TianjiState::host_arrival_ns)
      .def_readonly("read_timestamp_ns", &TianjiState::read_timestamp_ns)
      .def_readonly("fault_code", &TianjiState::fault_code)
      .def_readonly("valid", &TianjiState::valid)
      .def("as_dict", &stateToDict);

  py::class_<TianjiStatus>(module, "TianjiStatus")
      .def_readonly("mode", &TianjiStatus::mode)
      .def_readonly("target_sequence", &TianjiStatus::target_sequence)
      .def_readonly("consumed_sequence", &TianjiStatus::consumed_sequence)
      .def_readonly("trajectory_sequence", &TianjiStatus::trajectory_sequence)
      .def_readonly("trajectory_done_sequence", &TianjiStatus::trajectory_done_sequence)
      .def_readonly("trajectory_at_target", &TianjiStatus::trajectory_at_target)
      .def_readonly("trajectory_settled", &TianjiStatus::trajectory_settled)
      .def_readonly("ik_success_count", &TianjiStatus::ik_success_count)
      .def_readonly("ik_failure_count", &TianjiStatus::ik_failure_count)
      .def_readonly("command_timeout_count", &TianjiStatus::command_timeout_count)
      .def_readonly("scheduler_warning_count", &TianjiStatus::scheduler_warning_count)
      .def_readonly("target_age_ns", &TianjiStatus::target_age_ns)
      .def_readonly("last_ik_status", &TianjiStatus::last_ik_status)
      .def_readonly("fault_code", &TianjiStatus::fault_code)
      .def_readonly("timestamp_ns", &TianjiStatus::timestamp_ns)
      .def_readonly("planner_hz", &TianjiStatus::planner_hz)
      .def_readonly("io_hz", &TianjiStatus::io_hz)
      .def_readonly("command_period_ms", &TianjiStatus::command_period_ms)
      .def_readonly("running", &TianjiStatus::running)
      .def_readonly("trajectory_active", &TianjiStatus::trajectory_active)
      .def_readonly("scheduler_degraded", &TianjiStatus::scheduler_degraded)
      .def_readonly("command_timed_out", &TianjiStatus::command_timed_out)
      .def_readonly("feedback_ready", &TianjiStatus::feedback_ready)
      .def_readonly("command_ready", &TianjiStatus::command_ready)
      .def_property_readonly("fault_message", [](const TianjiStatus &status) {
        return std::string(status.fault_message.data());
      })
      .def("as_dict", &statusToDict);

  py::class_<NativeTianjiController>(module, "NativeTianjiController")
      .def(py::init(
               [](const std::string &robot_ip,
                  const std::string &kinematics_config_path, int planner_hz,
                  int io_hz, double command_timeout_s,
                  double max_tcp_linear_velocity_m_s,
                  double max_tcp_angular_velocity_rad_s, int velocity_ratio,
                  int acceleration_ratio, const py::handle &left_joint_min_rad,
                  const py::handle &left_joint_max_rad,
                  const py::handle &right_joint_min_rad,
                  const py::handle &right_joint_max_rad,
                  bool use_application_joint_limits, int realtime_priority,
                  int cpu_affinity, bool simulate,
                  double max_joint_velocity_deg_s,
                  double ik_safety_velocity_scale, bool enable_workspace_check,
                  const py::handle &workspace_min_m,
                  const py::handle &workspace_max_m,
                  bool enable_inter_arm_distance_check,
                  double min_tcp_distance_m,
                  const py::handle &pd_joint_stiffness,
                  const py::handle &pd_joint_damping,
                  const py::handle &left_tool_kine,
                  const py::handle &left_tool_dyn,
                  const py::handle &right_tool_kine,
                  const py::handle &right_tool_dyn) {
                 return new NativeTianjiController(
                     robot_ip, kinematics_config_path, planner_hz, io_hz,
                     command_timeout_s, max_tcp_linear_velocity_m_s,
                     max_tcp_angular_velocity_rad_s, velocity_ratio,
                     acceleration_ratio, toArm(left_joint_min_rad, "left_joint_min_rad"),
                     toArm(left_joint_max_rad, "left_joint_max_rad"),
                     toArm(right_joint_min_rad, "right_joint_min_rad"),
                     toArm(right_joint_max_rad, "right_joint_max_rad"),
                     use_application_joint_limits, realtime_priority, cpu_affinity,
                     simulate, max_joint_velocity_deg_s, ik_safety_velocity_scale,
                     enable_workspace_check,
                     toVec3(workspace_min_m, "workspace_min_m"),
                     toVec3(workspace_max_m, "workspace_max_m"),
                     enable_inter_arm_distance_check, min_tcp_distance_m,
                     toArm(pd_joint_stiffness, "pd_joint_stiffness"),
                     toArm(pd_joint_damping, "pd_joint_damping"),
                     toArray<double, 6>(left_tool_kine, "left_tool_kine"),
                     toArray<double, 10>(left_tool_dyn, "left_tool_dyn"),
                     toArray<double, 6>(right_tool_kine, "right_tool_kine"),
                     toArray<double, 10>(right_tool_dyn, "right_tool_dyn"));
               }),
           py::arg("robot_ip"), py::arg("kinematics_config_path"),
           py::arg("planner_hz") = 300, py::arg("io_hz") = 1000,
           py::arg("command_timeout_s") = 0.5,
           py::arg("max_tcp_linear_velocity_m_s") = 0.5,
           py::arg("max_tcp_angular_velocity_rad_s") = 1.0,
           py::arg("velocity_ratio") = 100, py::arg("acceleration_ratio") = 100,
           py::arg("left_joint_min_rad") = NativeTianjiController::DefaultJointLowerLimit(),
           py::arg("left_joint_max_rad") = NativeTianjiController::DefaultJointUpperLimit(),
           py::arg("right_joint_min_rad") = NativeTianjiController::DefaultJointLowerLimit(),
           py::arg("right_joint_max_rad") = NativeTianjiController::DefaultJointUpperLimit(),
           py::arg("use_application_joint_limits") = false,
           py::arg("realtime_priority") = 0, py::arg("cpu_affinity") = -1,
           py::arg("simulate") = false, py::arg("max_joint_velocity_deg_s") = 180.0,
           py::arg("ik_safety_velocity_scale") = 1.0,
           py::arg("enable_workspace_check") = false,
           py::arg("workspace_min_m") = std::array<double, 3>{-1.2, -1.2, 0.0},
           py::arg("workspace_max_m") = std::array<double, 3>{1.2, 1.2, 1.5},
           py::arg("enable_inter_arm_distance_check") = false,
           py::arg("min_tcp_distance_m") = 0.18,
           py::arg("pd_joint_stiffness") = NativeTianjiController::DefaultJointStiffness(),
           py::arg("pd_joint_damping") = NativeTianjiController::DefaultJointDamping(),
           py::arg("left_tool_kine") = std::array<double, 6>{},
           py::arg("left_tool_dyn") = std::array<double, 10>{},
           py::arg("right_tool_kine") = std::array<double, 6>{},
           py::arg("right_tool_dyn") = std::array<double, 10>{})
#ifdef LIBPYTIANJI_WITH_ROBOGUARD
      .def("configure_collision_guard", [](NativeTianjiController &controller, const py::object &station) {
             controller.configureCollisionGuard(nativeStationGuard(station));
           }, py::arg("station"), "Configure an independent native guard before starting the sender.")
#endif
      .def("start", &NativeTianjiController::start,
           "Start native planner and SDK I/O threads.",
           py::call_guard<py::gil_scoped_release>())
      .def("submit_cartesian_targets",
           [](NativeTianjiController &controller, const py::handle &left,
              const py::handle &right, const py::handle &active, const py::handle &updated) {
             const auto left_pose = toPose(left, "left_pose");
             const auto right_pose = toPose(right, "right_pose");
             const auto mask = toMask(active);
             const auto update_mask = toMask(updated);
             py::gil_scoped_release release;
             return controller.submitCartesianTargets(left_pose, right_pose, mask, update_mask);
           },
           py::arg("left_pose"), py::arg("right_pose"),
           py::arg("active_mask") = py::none(), py::arg("update_mask") = py::none())
      .def("request_joint_trajectory",
           [](NativeTianjiController &controller, const py::handle &left,
              const py::handle &right, double duration_s) {
             const auto left_q = toArm(left, "left_q");
             const auto right_q = toArm(right, "right_q");
             py::gil_scoped_release release;
             return controller.requestJointTrajectory(left_q, right_q, duration_s);
           },
           py::arg("left_q"), py::arg("right_q"), py::arg("duration_s"))
      .def("wait_for_trajectory", &NativeTianjiController::waitForTrajectory,
           py::arg("timeout_s"), py::call_guard<py::gil_scoped_release>())
      .def("get_state", &NativeTianjiController::getState,
           py::call_guard<py::gil_scoped_release>())
      .def("get_status", &NativeTianjiController::getStatus)
      .def("get_recording_target", [](const NativeTianjiController &controller) {
        RecordingTarget target;
        {
          py::gil_scoped_release release;
          target = controller.getRecordingTarget();
        }
        return targetToDict(target);
      })
      .def("drain_recording_events", [](NativeTianjiController &controller) {
        py::list result;
        for (const auto &event : controller.drainRecordingEvents()) result.append(eventToDict(event));
        return result;
      })
      .def("configure_trajectory_settling", &NativeTianjiController::configureTrajectorySettling,
           py::arg("position_rad"), py::arg("velocity_rad_s"), py::arg("duration_s"),
           py::arg("min_samples"), py::arg("timeout_s"), py::arg("feedback_max_age_s"))
      .def("configure_simulated_feedback", &NativeTianjiController::configureSimulatedFeedback,
           py::arg("response_gain"), py::arg("publish") = true)
      .def("use_simulated_pinocchio", &NativeTianjiController::useSimulatedPinocchio,
           py::arg("enabled") = true)
      .def("set_recording_enabled", &NativeTianjiController::setRecordingEnabled)
      .def("cancel", &NativeTianjiController::cancel)
      .def("stop", &NativeTianjiController::stop,
           py::call_guard<py::gil_scoped_release>())
      .def("estop", &NativeTianjiController::estop,
           py::call_guard<py::gil_scoped_release>())
      .def_static("identity_pose", &NativeTianjiController::identityPose)
      .def_static("interpolate_pose", &NativeTianjiController::interpolatePose,
                  py::arg("start"), py::arg("end"), py::arg("alpha"))
      .def_static("pose_translation_distance",
                  &NativeTianjiController::poseTranslationDistance)
      .def_static("pose_angular_distance",
                  &NativeTianjiController::poseAngularDistance)
      .def_static("minimum_jerk", &NativeTianjiController::minimumJerk);
}
