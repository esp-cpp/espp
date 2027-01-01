#include <pybind11/pybind11.h>

#include "event_manager.hpp"
#include "stop_registry.h"

#define STRINGIFY(x) #x
#define MACRO_STRINGIFY(x) STRINGIFY(x)

namespace py = pybind11;

void py_init_module_espp(py::module &m);
// Hand-written bindings for the `rtps` component (see rtps_bindings.cpp for why they are not
// generated). Must run after py_init_module_espp so shared types (e.g. Logger::Verbosity) and the
// module's classes are already registered. The cdr component has no python bindings: its C++ API
// is template-based, and the python side of a message is a plain pycdr2 dataclass instead (see
// the cdr component README).
void py_init_rtps(py::module &m);
// Hand-written bindings for espp::SocketReactor (litgen cannot parse it; see
// socket_reactor_bindings.cpp). Runs after py_init_module_espp so UdpSocket / Socket::Info /
// Logger::Verbosity are already registered.
void py_init_socket_reactor(py::module &m);
// Hand-written bindings for espp::OdriveNative + the fibre stream framing helpers (std::function
// accessors with std::error_code& and std::span wire APIs; see odrive_native_bindings.cpp). Runs
// after py_init_module_espp so Logger::Verbosity is already registered.
void py_init_odrive_native(py::module &m);
// Hand-written bindings for the espp stream_frame codec (Frame / StreamParser /
// build_frame / ...) and espp::Dispatcher. Both are header-only and
// dependency-free; kept out of the generated bindings (see dispatcher_bindings.cpp).
void py_init_dispatcher(py::module &m);
// Hand-written bindings for the `wdi` (Wheelchair Digital Interface) protocol core
// (reports / bitfields, header-only + dependency-free; see wdi_bindings.cpp).
void py_init_wdi(py::module &m);
// Hand-written bindings for the planar math (angle helpers, Pose2d / Twist2d) and the
// drive_kinematics component (templates litgen cannot specialize; see planar_bindings.cpp).
void py_init_planar(py::module &m);
// Hand-written bindings for the control components: plant, adrc, and control_loop's ControlLoop and
// DifferentialDrive (span / complex builders and aliased value types litgen cannot bind; see
// control_bindings.cpp). Runs after py_init_planar (DiffDriveKinematics, Pose2d).
void py_init_control(py::module &m);
// Hand-written bindings for the linkage component: FiveBar / JointMap in double and float, and the
// espp.linkage submodule (Bend, Side, AngleRange); templates litgen cannot specialize (see
// linkage_bindings.cpp).
void py_init_linkage(py::module &m);

// And its Workspace (workspace_bindings.cpp), after the linkages it is built on.
void py_init_workspace(py::module &m);
// Hand-written bindings for the collision component: the espp.collision submodule (shapes, frames,
// distance() and are_apart(), in 2D and 3D); templates again (see collision_bindings.cpp).
void py_init_collision(py::module &m);
// Hand-written bindings for the render2d component: the espp.render2d submodule (looks at what
// python owns, which has to be kept alive; see render2d_bindings.cpp). Runs after
// py_init_collision, whose frames and shapes it takes.
void py_init_render2d(py::module &m);
// LCARS draws into the Renderer registered by py_init_render2d.
void py_init_lcars(py::module &m);
// Hand-written bindings for the components that draw in 3D: the espp.render3d, espp.gltf and
// espp.png submodules (spans into what python owns, which has to be kept alive; see
// render3d_bindings.cpp). Runs after py_init_collision, whose frames and shapes they take.
void py_init_render3d(py::module &m);

// This builds the native python extension module `espp._espp`, which the
// `espp` python package (python_bindings/espp/__init__.py) re-exports.
PYBIND11_MODULE(_espp, m) {
#ifdef VERSION_INFO
  m.attr("__version__") = MACRO_STRINGIFY(VERSION_INFO);
#else
  m.attr("__version__") = "dev";
#endif

  py_init_module_espp(m);
  py_init_rtps(m);
  py_init_socket_reactor(m);
  py_init_odrive_native(m);
  py_init_dispatcher(m);
  py_init_wdi(m);
  py_init_planar(m);
  py_init_control(m);
  py_init_linkage(m);
  py_init_workspace(m);
  py_init_collision(m);
  py_init_render2d(m);
  py_init_lcars(m);
  py_init_render3d(m);

  // Stop the threads of every live Task / Timer / TrajectoryPlanner / ... before the interpreter
  // finalises (see stop_registry.h): their destructors run during finalisation, when a thread
  // waiting for the GIL to run its python callback could never get it, so the join would hang.
  //
  // The EventManager is a C++ singleton that python never owns, so it is not in the registry; its
  // topic threads run python callbacks and it holds python callables. Stop the threads and drop the
  // callables now, with the GIL released so a callback in progress can finish, instead of in its
  // destructor at C++ static destruction, after the interpreter is gone.
  py::module_::import("atexit").attr("register")(py::cpp_function([]() {
    espp::py_detail::StopRegistry::instance().stop_all();
    py::gil_scoped_release release;
    espp::EventManager::get().clear();
  }));
}
