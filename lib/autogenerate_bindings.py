# NOTE: litgen is imported lazily (inside the functions that need it) so the postprocess passes
# below can be imported and reapplied to the generated file without a litgen environment.
import os
import re

# NOTE: cdr.hpp is intentionally NOT generated here. The cdr component's API is template-based
# (compiler-generated serialization per struct type), which litgen cannot bind generically — and it
# needs no python bindings: the python side of a CDR message is a plain pycdr2 dataclass with the
# same wire format (see components/cdr/README.md).


# ////////////////////////////////////////////////////////////////////////////////////////////////
# Parse-time preprocessing
# ////////////////////////////////////////////////////////////////////////////////////////////////
# srcmlcpp mis-parses a class when its members carry a C++20 trailing `requires` clause (e.g.
# `T angle(...) const requires std::is_floating_point<T>::value { ... }` in Vector2d). The class
# scope is lost, so litgen emits members as stray free functions and does not specialize the
# template class at all. The constraint is irrelevant to bindings, so we strip trailing requires
# clauses before parsing. The pattern is anchored to a function signature `) [const] [noexcept]`
# (and stops at the body `{` or `;`) so it never touches the word "requires" in comments or strings.
_TRAILING_REQUIRES = re.compile(r"(\)\s*(?:const\s*)?(?:noexcept\s*)?)requires\b[^{};]*?(?=[{;])")


# Preprocessor conditions the python module is built with, resolved before parsing. srcmlcpp drops
# every #if region it is not told to keep, which would lose e.g. BaseComponent::set_log_tag() and
# Logger::set_tag() (only declared when ESPP_LOGGER_MUTABLE_TAG, which host / python builds turn on;
# see logger.hpp). Each `#if NAME` block becomes its #if branch (value true) or its #else branch.
_RESOLVED_CONDITIONS = {"ESPP_LOGGER_MUTABLE_TAG": True}


def _resolve_conditions(code: str) -> str:
    out = []
    # one entry per open #if we are resolving or nested inside: (resolved?, keep this branch?)
    stack = []
    for line in code.splitlines(keepends=True):
        directive = re.match(r"\s*#\s*(if|ifdef|ifndef|elif|else|endif)\b\s*(\w*)", line)
        if directive:
            kind, name = directive.groups()
            if kind in ("if", "ifdef", "ifndef"):
                if kind == "if" and name in _RESOLVED_CONDITIONS:
                    stack.append((True, _RESOLVED_CONDITIONS[name]))
                    continue
                stack.append((False, True))
            elif kind == "elif" and stack and stack[-1][0]:
                raise ValueError(f"#elif in a resolved #if block is not supported: {line!r}")
            elif kind == "else" and stack and stack[-1][0]:
                stack[-1] = (True, not stack[-1][1])
                continue
            elif kind == "endif" and stack:
                resolved, _ = stack.pop()
                if resolved:
                    continue
        if all(keep for resolved, keep in stack if resolved):
            out.append(line)
    return "".join(out)


# litgen leaves a struct member out of the struct's python constructor when its type's spelling
# contains a space, so ThreadPool::Config's `std::array<std::size_t, kNumBands>` members would only
# be settable after construction. Spell them without the space, and with the namespace-scope
# constant (kNumBands is ThreadPool's own alias of it), so the generated lambda compiles.
_TYPE_SPELLINGS = {
    "std::array<std::size_t, kNumBands>": "std::array<std::size_t,espp::kNumQosBands>",
}


# A member's trailing comment that wraps onto more lines - `///< ...` continued by more `///<`
# lines, or a `/**< ... */` block - reaches litgen as its first line only, and the rest lands in
# the .pyi stub as bare text (a syntax error). Join each such comment onto one line.
_CONTINUED_TRAILING = re.compile(r"(///<[^\n]*)\n[ \t]*///<")
_TRAILING_BLOCK = re.compile(r"/\*\*<.*?\*/", re.DOTALL)


def _join_trailing_comments(code: str) -> str:
    while True:
        code, n = _CONTINUED_TRAILING.subn(r"\1", code)
        if n == 0:
            break
    return _TRAILING_BLOCK.sub(lambda m: re.sub(r"\s*\n\s*", " ", m.group(0)), code)


# `static inline const T name = ...` makes litgen name the stub type `inline T`, which is not
# python; `inline` changes nothing for the bindings.
_STATIC_INLINE = re.compile(r"\bstatic inline const\b")


def _code_preprocess(code: str) -> str:
    code = _resolve_conditions(code)
    for old, new in _TYPE_SPELLINGS.items():
        code = code.replace(old, new)
    code = _join_trailing_comments(code)
    code = _STATIC_INLINE.sub("static const", code)
    return _TRAILING_REQUIRES.sub(r"\1", code)


# ////////////////////////////////////////////////////////////////////////////////////////////////
# Post-processing of the generated pybind code
# ////////////////////////////////////////////////////////////////////////////////////////////////
# litgen/srcmlcpp have two bugs we cannot fix via options (see lib/README):
#   * srcML inner-struct bug (srcML #2033): classes with a nested Config/etc. struct get a bogus
#     `py::init<>() // implicit default constructor`, even though they are not default-constructible.
#   * Nested structs of *template* classes (RangeMapper<T>::Config, Bezier<T>::Config) and the
#     pyClass variable references for them are emitted without the template argument.
# These used to be fixed by hand after every regeneration. _postprocess_generated() reapplies them
# automatically so the generated file compiles as-is.

# Map of "main class" pyClass chain-head variable -> replacement for its bogus implicit default
# constructor. An empty string removes the constructor entirely (class is not constructible here).
_IMPLICIT_CTOR_FIX = {
    "pyClassLogger": ".def(py::init<const espp::Logger::Config &>())",
    "pyClassGaussian": ".def(py::init<const espp::Gaussian::Config &>())",
    "pyClassPid": ".def(py::init<const espp::Pid::Config &>())",
    "pyClassTcpSocket": ".def(py::init<const espp::TcpSocket::Config &>())",
    "pyClassUdpSocket": ".def(py::init<const espp::UdpSocket::Config &>())",
    "pyClassJoystick": ".def(py::init<const espp::Joystick::Config &>())",
    "pyClassTimer": (
        ".def(py::init<const espp::Timer::Config &>())\n"
        "      .def(py::init<const espp::Timer::AdvancedConfig &>())"
    ),
    "pyClassThreadPool": ".def(py::init<const espp::ThreadPool::Config &>())",
    "pyClassTrajectoryPlanner": ".def(py::init<const espp::TrajectoryPlanner::Config &>())",
    "pyClassBattery": ".def(py::init<const espp::Battery::Config &>())",
    "pyClassBatteryLipo": ".def(py::init<const espp::BatteryLipo::Config &>())",
    "pyClassBatteryLion": ".def(py::init<const espp::BatteryLion::Config &>())",
    "pyClassBezier_espp_Vector2f": (
        ".def(py::init<const espp::Bezier<espp::Vector2f>::Config &>())\n"
        "      .def(py::init<const espp::Bezier<espp::Vector2f>::WeightedConfig &>())"
    ),
    "pyClassTask": (
        ".def(py::init<const espp::Task::callback_no_params_fn &, "
        "const ::espp::Task::BaseConfig &>())\n"
        "      .def(py::init<const espp::Task::callback_no_params_fn &, "
        "const ::espp::Task::BaseConfig &, espp::Logger::Verbosity>())"
    ),
    "pyClassSocket": "",  # base class: drop the bogus default constructor entirely
    # RTSP: abstract base packetizers must not be constructible; the concrete ones take a Config.
    "pyClassRtpDepacketizer": "",  # abstract base
    "pyClassRtpPacketizer": "",  # abstract base
    "pyClassGenericDepacketizer": ".def(py::init<const espp::GenericDepacketizer::Config &>())",
    "pyClassGenericPacketizer": ".def(py::init<const espp::GenericPacketizer::Config &>())",
    "pyClassH264Depacketizer": ".def(py::init<const espp::H264Depacketizer::Config &>())",
    "pyClassH264Packetizer": ".def(py::init<const espp::H264Packetizer::Config &>())",
    "pyClassMjpegDepacketizer": ".def(py::init<const espp::MjpegDepacketizer::Config &>())",
    "pyClassMjpegPacketizer": ".def(py::init<const espp::MjpegPacketizer::Config &>())",
    "pyClassRtspClient": ".def(py::init<const espp::RtspClient::Config &>())",
    "pyClassRtspServer": ".def(py::init<const espp::RtspServer::Config &>())",
    "pyClassRtspSession": (
        ".def(py::init<std::shared_ptr<espp::TcpSocket>, const espp::RtspSession::Config &>())"
    ),
}


def _fix_implicit_default_ctors(code: str) -> str:
    for chain_head, replacement in _IMPLICIT_CTOR_FIX.items():
        pattern = re.compile(
            r"\n  " + re.escape(chain_head) + r"\n"
            r"      \.def\(py::init<>\(\)\) // implicit default constructor\n"
        )
        new_line = (f"\n  {chain_head}\n      {replacement}\n") if replacement else f"\n  {chain_head}\n"
        code, n = pattern.subn(lambda m, nl=new_line: nl, code)
        if n == 0 and replacement:
            # No bogus constructor to replace (e.g. a protected constructor in the header stops
            # litgen from emitting one), but no real one either: add it after the chain head.
            bare = re.compile(r"\n  " + re.escape(chain_head) + r"\n(?!      \.def\(py::init)")
            code, n = bare.subn(lambda m, nl=new_line: nl, code)
        if n != 1:
            print(f"WARNING: implicit-ctor fix for {chain_head} applied {n} times (expected 1)")
    return code


def _fix_template_class_nested(code: str) -> str:
    # Bezier: single specialization (espp::Vector2f). The outer class is already emitted correctly,
    # but its nested Config/WeightedConfig and the bare `pyClassBezier` references are not. These
    # patterns occur only in the Bezier section, so a global replace is safe. `(?!\w)` avoids
    # touching the correctly-suffixed variables (pyClassBezier_espp_Vector2f, *_ClassConfig).
    code = code.replace("espp::Bezier::", "espp::Bezier<espp::Vector2f>::")
    code = re.sub(r"pyClassBezier(?!\w)", "pyClassBezier_espp_Vector2f", code)

    # RangeMapper: two specializations (<int>, <float>) share the raw `espp::RangeMapper::` text and
    # bare `pyClassRangeMapper`, so they must be fixed per-block.
    code = _fix_specialized_block(
        code, "pyClassRangeMapper_int", "pyClassRangeMapper_float",
        "espp::RangeMapper", "int", "pyClassRangeMapper",
    )
    code = _fix_specialized_block(
        code, "pyClassRangeMapper_float", None,
        "espp::RangeMapper", "float", "pyClassRangeMapper",
    )

    # Vector2d: two specializations (<int>, <float>), same nested/bare-reference issue as RangeMapper.
    code = _fix_specialized_block(
        code, "pyClassVector2d_int", "pyClassVector2d_float",
        "espp::Vector2d", "int", "pyClassVector2d",
    )
    code = _fix_specialized_block(
        code, "pyClassVector2d_float", None,
        "espp::Vector2d", "float", "pyClassVector2d",
    )
    code = _fix_vector2d_index(code)
    code = _fix_3d_math(code)
    return code


def _fix_vector2d_index(code: str) -> str:
    # Vector2d's operator[] is not range-checked and has a const and a non-const overload (which
    # read the same from python): bind a __getitem__ / __setitem__ that take python's indices
    # (-1 is y) and raise IndexError outside them, as the sequence protocol expects, and __len__,
    # as for Vector3d.
    for targ in ("int", "float"):
        v = re.escape(f"espp::Vector2d<{targ}>")
        doc = r'(?:\s*"(?:[^"\\]|\\.)*")+'
        mutable = re.compile(r'\.def\(\s*"__getitem__",\s*py::overload_cast<size_t>\(&' + v +
                             r'::operator\[\]\),\s*py::arg\("index"\),' + doc + r'\s*\)')
        const = re.compile(r'\.def\(\s*"__getitem__",\s*py::overload_cast<size_t>\(&' + v +
                           r'::operator\[\], py::const_\),\s*py::arg\("index"\),' + doc + r'\s*\)')
        code, n1 = mutable.subn("", code)
        vt = f"espp::Vector2d<{targ}>"
        index = ('          if (index < 0) index += 2;\n'
                 '          if (index < 0 || index >= 2) throw py::index_error("Vector2d index out of range");\n')
        code, n2 = const.subn(
            f'.def("__getitem__", [](const {vt} &self, py::ssize_t index) {{\n{index}'
            f'          return self[static_cast<size_t>(index)];\n'
            f'        }}, py::arg("index"), "The element at index (0 = x, 1 = y; -1 = y).")\n'
            f'    .def("__setitem__", []({vt} &self, py::ssize_t index, {targ} value) {{\n{index}'
            f'          self[static_cast<size_t>(index)] = value;\n'
            f'        }}, py::arg("index"), py::arg("value"), "Set the element at index.")\n'
            f'    .def("__len__", [](const {vt} &) {{ return 2; }}, "2: x and y.")', code)
        if n1 != 1 or n2 != 1:
            raise _BindingFixError(f"Vector2d<{targ}> __getitem__ matched {n1} / {n2} times")
    return code


# The 3D math (vector3d.hpp, quaternion.hpp), bound for float and double. litgen leaves the class
# templates' own names unspecialized inside their blocks (`&espp::Quaternion::rotate`), and the
# class-scope aliases (`Vector`, `Euler`) and the member defaults (`Vector3d<T>::unit_x()`)
# unqualified; each specialization's block gets its template argument spelled out.
_MATH_3D_ALIASES = {
    "Vector": "espp::Vector3d",
    "Euler": "espp::EulerAngles",
    "AxisAngle": "espp::AxisAngle",
    "SwingTwist": "espp::SwingTwist",
}


class _BindingFixError(RuntimeError):
    """A post-processing step for the 3D math found nothing to fix: the generated code changed."""


def _fix_3d_math(code: str) -> str:
    def fail(what: str) -> None:
        # not a warning: a missed fix could leave, say, the unchecked operator[] bound
        raise _BindingFixError(f"3D math fix: {what}")

    for targ, next_targ in (("float", "double"), ("double", None)):
        for name in ("Vector3d", "EulerAngles", "AxisAngle", "Quaternion", "SwingTwist"):
            start_var = f"pyClass{name}_{targ}"
            next_var = f"pyClass{name}_{next_targ}" if next_targ else None
            start = code.find(f"auto {start_var} =")
            if start < 0:
                fail(f"{start_var} not found")
            if next_var is not None:
                end = code.find(f"auto {next_var} =", start)
                if end < 0:
                    fail(f"{next_var} not found after {start_var}")
            else:
                m = re.search(r"\n  auto pyClass", code[start + 1:])
                end = (start + 1 + m.start()) if m else len(code)
            block = code[start:end]
            # the templates' own names, bare (not already followed by a template argument list,
            # nor the start of a longer name)
            block = re.sub(r"\bespp::(Vector3d|Quaternion|EulerAngles|AxisAngle|SwingTwist)(?![<\w])",
                           rf"espp::\1<{targ}>", block)
            # unqualified uses: Vector3d<T> / Vector3d<float> in member defaults
            block = re.sub(r"(?<![:\w])Vector3d<(?:T|float|double)>", f"espp::Vector3d<{targ}>", block)
            # class-scope aliases in overload_cast<...> argument lists
            for alias, full in _MATH_3D_ALIASES.items():
                block = re.sub(rf"(?<=[<(,] )const {alias} &|(?<=[<(])const {alias} &",
                               f"const {full}<{targ}> &", block)
            code = code[:start] + block + code[end:]
    # Vector3d's operator[] is not range-checked (and has a const and a non-const overload, which
    # read the same from python): bind a __getitem__ / __setitem__ that take python's indices
    # (-1 is z) and raise IndexError outside them, as the sequence protocol expects, and __len__.
    for targ in ("float", "double"):
        v = re.escape(f"espp::Vector3d<{targ}>")
        doc = r'(?:\s*"(?:[^"\\]|\\.)*")+'
        mutable = re.compile(r'\.def\(\s*"__getitem__",\s*py::overload_cast<size_t>\(&' + v +
                             r'::operator\[\]\),\s*py::arg\("index"\),' + doc + r'\s*\)')
        const = re.compile(r'\.def\(\s*"__getitem__",\s*py::overload_cast<size_t>\(&' + v +
                           r'::operator\[\], py::const_\),\s*py::arg\("index"\),' + doc + r'\s*\)')
        code, n1 = mutable.subn("", code)
        vt = f"espp::Vector3d<{targ}>"
        index = ('          if (index < 0) index += 3;\n'
                 '          if (index < 0 || index >= 3) throw py::index_error("Vector3d index out of range");\n')
        code, n2 = const.subn(
            f'.def("__getitem__", [](const {vt} &self, py::ssize_t index) {{\n{index}'
            f'          return self[static_cast<size_t>(index)];\n'
            f'        }}, py::arg("index"), "The element at index (0 = x, 1 = y, 2 = z; -1 = z).")\n'
            f'    .def("__setitem__", []({vt} &self, py::ssize_t index, {targ} value) {{\n{index}'
            f'          self[static_cast<size_t>(index)] = value;\n'
            f'        }}, py::arg("index"), py::arg("value"), "Set the element at index.")\n'
            f'    .def("__len__", [](const {vt} &) {{ return 3; }}, "3: x, y and z.")', code)
        if n1 != 1 or n2 != 1:
            fail(f"Vector3d<{targ}> __getitem__ matched {n1} / {n2} times")
    # Extra members, before the first of each class's own: a readable repr (as the constructor
    # would be called), copies (python's `=` shares the object, and `+=` changes it in place), and
    # scalar * vector.
    copies = ('.def(py::init<const {t} &>(), py::arg("other"), "A copy of another.")\n'
              '    .def("__copy__", [](const {t} &self) {{ return {t}(self); }})\n'
              '    .def("__deepcopy__", [](const {t} &self, py::dict) {{ return {t}(self); }}, '
              'py::arg("memo"))\n    ')
    extras = {
        "Vector3d": ('"Vector3d_{a}({{}}, {{}}, {{}})", s.x(), s.y(), s.z()', True,
                     '.def("__rmul__", [](const {t} &self, {a} k) {{ return self * k; }}, py::arg("k"), '
                     '"k * v: the vector scaled.")\n    '),
        "Quaternion": ('"Quaternion_{a}({{}}, {{}}, {{}}, {{}})", s.w(), s.x(), s.y(), s.z()', True, ""),
        "EulerAngles": ('"EulerAngles_{a}(roll={{}}, pitch={{}}, yaw={{}})", s.roll, s.pitch, s.yaw',
                        False, ""),
        "AxisAngle": ('"AxisAngle_{a}(axis=Vector3d_{a}({{}}, {{}}, {{}}), angle={{}})", s.axis.x(), '
                      's.axis.y(), s.axis.z(), s.angle', False, ""),
        "SwingTwist": ('"SwingTwist_{a}(swing=Quaternion_{a}({{}}, {{}}, {{}}, {{}}), twist=Quaternion_{a}('
                       '{{}}, {{}}, {{}}, {{}}))", s.swing.w(), s.swing.x(), s.swing.y(), s.swing.z(), '
                       's.twist.w(), s.twist.x(), s.twist.y(), s.twist.z()', False, ""),
    }
    for targ in ("float", "double"):
        for name, (fmt_args, copyable, more) in extras.items():
            t = f"espp::{name}<{targ}>"
            head = re.search(rf'py::class_<espp::{name}<{targ}>>\s*\(\s*m,\s*"{name}_{targ}"', code)
            if not head:
                fail(f"no class {name}<{targ}> for its extra members")
            first_def = code.find(".def(", head.end())
            if first_def < 0:
                fail(f"no members in {name}<{targ}>")
            added = (f'.def("__repr__", [](const {t} &s) {{\n'
                     f'          return fmt::format({fmt_args.format(a=targ)});\n'
                     f'        }})\n    ')
            if copyable:
                added += copies.format(t=t)
            added += more.format(t=t, a=targ)
            code = code[:first_def] + added + code[first_def:]
    # pybind11 writes a function's signature when it is defined, naming a class not yet
    # registered by its C++ name: Quaternion.swing_twist would return "espp::SwingTwist<float>".
    # SwingTwist's constructor takes Quaternions, so neither order works whole; register the
    # SwingTwist classes (without their members) ahead of the Quaternions, and add their members
    # where litgen put them.
    for targ in ("float", "double"):
        var = f"pyClassSwingTwist_{targ}"
        start = code.find(f"auto {var} =")
        anchor = code.find("auto pyClassQuaternion_float =")
        if start < 0 or anchor < 0 or anchor > start:
            fail(f"could not move {var} ahead of the Quaternions")
        first_def = code.find(".def(", start)
        head = code[start:first_def].rstrip()
        code = code[:start] + f"{var}\n    " + code[first_def:]
        code = code[:anchor] + head + ";\n" + code[anchor:]
    return code


def _fix_specialized_block(code, start_var, next_var, raw_type, targ, bare_pyclass):
    start = code.find(f"auto {start_var} =")
    if start < 0:
        return code
    if next_var is not None:
        end = code.find(f"auto {next_var} =", start)
    else:
        # end of this specialization's block: the next top-level `  auto pyClass...` declaration.
        m = re.search(r"\n  auto pyClass", code[start + 1:])
        end = (start + 1 + m.start()) if m else len(code)
    if end < 0:
        end = len(code)
    block = code[start:end]
    # Add the template argument to every bare use of the class (both `raw_type::Member` and
    # bare-type uses like `const raw_type &` / `py::class_<raw_type>`). `(?!<)` skips uses that are
    # already specialized (e.g. the `py::class_<espp::Vector2d<int>>` header itself).
    block = re.sub(re.escape(raw_type) + r"(?!<)", f"{raw_type}<{targ}>", block)
    block = re.sub(re.escape(bare_pyclass) + r"(?!\w)", f"{start_var}", block)
    return code[:start] + block + code[end:]


# Methods that exist as BOTH an instance and a static overload of the same name (e.g.
# `Task::get_id()` and `static Task::get_id(const Task&)`). litgen binds both, but pybind11 refuses
# to register a static and instance method under one name (fails at import). Drop the static one.
_STATIC_INSTANCE_DUP_METHODS = ["get_id"]


def _remove_static_instance_dups(code: str) -> str:
    for name in _STATIC_INSTANCE_DUP_METHODS:
        # Remove the `.def_static("name", ... )` block up to (not including) the next binding.
        code = re.sub(
            r"\n      \.def_static\(\"" + re.escape(name) + r"\",.*?(?=\n      \.def)",
            "",
            code,
            flags=re.DOTALL,
        )
    return code


# litgen drops the base class and std::shared_ptr holder for the RTP packetizer hierarchy and
# JpegFrame. These are returned/stored as std::shared_ptr (callbacks, RtpDepacketizer factories), so
# pybind needs the shared_ptr holder, and the inheritance so derived/base convert. Map class name ->
# full `py::class_<...>` template arguments (base classes must precede the holder, and a base must be
# registered before its derived class, which matches the header/generation order).
_CLASS_HOLDER_FIX = {
    "JpegFrame": "espp::JpegFrame, std::shared_ptr<espp::JpegFrame>",
    "RtpDepacketizer": "espp::RtpDepacketizer, std::shared_ptr<espp::RtpDepacketizer>",
    "RtpPacketizer": "espp::RtpPacketizer, std::shared_ptr<espp::RtpPacketizer>",
    "GenericDepacketizer":
        "espp::GenericDepacketizer, espp::RtpDepacketizer, std::shared_ptr<espp::GenericDepacketizer>",
    "GenericPacketizer":
        "espp::GenericPacketizer, espp::RtpPacketizer, std::shared_ptr<espp::GenericPacketizer>",
    "H264Depacketizer":
        "espp::H264Depacketizer, espp::RtpDepacketizer, std::shared_ptr<espp::H264Depacketizer>",
    "H264Packetizer":
        "espp::H264Packetizer, espp::RtpPacketizer, std::shared_ptr<espp::H264Packetizer>",
    "MjpegDepacketizer":
        "espp::MjpegDepacketizer, espp::RtpDepacketizer, std::shared_ptr<espp::MjpegDepacketizer>",
    "MjpegPacketizer":
        "espp::MjpegPacketizer, espp::RtpPacketizer, std::shared_ptr<espp::MjpegPacketizer>",
}


def _fix_class_holders(code: str) -> str:
    for name, args in _CLASS_HOLDER_FIX.items():
        # The trailing '>' ensures we match the bare `py::class_<espp::Name>` and not
        # `py::class_<espp::Name::Config>`.
        bare = f"py::class_<espp::{name}>"
        replacement = f"py::class_<{args}>"
        if bare in code:
            code = code.replace(bare, replacement)
        else:
            print(f"WARNING: class-holder fix for {name} did not match {bare}")
    return code


# litgen emits some RTSP nested type names / nested-struct static members unqualified inside the
# named-constructor lambda default arguments (e.g. `frame_callback_t`, `default_accept_task_stack_size_bytes`,
# `RtspSession::Config::...`), which do not resolve at namespace scope. Each bare name below is unique
# to one class in the generated output, so a guarded global replacement is safe. `(?<!::)` / `(?<![:\w])`
# avoid re-qualifying an already-qualified use. (These were previously fixed by a compile-error pass.)
_RTSP_QUALIFICATIONS = [
    (r"(?<!::)\b(frame_callback_t|jpeg_frame_callback_t|disconnect_callback_t)\b",
     r"espp::RtspClient::\1"),
    (r"(?<!::)\b(default_accept_task_stack_size_bytes|default_session_task_stack_size_bytes)\b",
     r"espp::RtspServer::Config::\1"),
    (r"(?<!::)\bdefault_control_task_stack_size_bytes\b",
     r"espp::RtspSession::Config::default_control_task_stack_size_bytes"),
    # RtspServer's ctor default references RtspSession::Config::... unqualified; prepend espp::.
    (r"(?<![:\w])RtspSession::Config::", r"espp::RtspSession::Config::"),
]


# litgen names ThreadPool's nested Job type and QosBand unqualified in py::overload_cast<...>.
_THREAD_POOL_QUALIFICATIONS = [
    (r"py::overload_cast<Job &&", "py::overload_cast<espp::ThreadPool::Job &&"),
    (r"(py::overload_cast<espp::ThreadPool::Job &&, )QosBand>", r"\1espp::QosBand>"),
]

# A defaulted std::chrono duration member becomes a `= {N}` lambda default, which does not compile
# (the duration's constructor is explicit); spell the type out.
_CHRONO_DEFAULT = re.compile(r"(std::chrono::(\w+) \w+ = )\{([^{}]*)\}")


def _fix_qualifications(code: str) -> str:
    for pattern, replacement in _THREAD_POOL_QUALIFICATIONS:
        code, n = re.subn(pattern, replacement, code)
        if n == 0:
            print(f"WARNING: qualification fix {pattern!r} matched nothing")
    code = _CHRONO_DEFAULT.sub(r"\1std::chrono::\2{\3}", code)
    return code


def _fix_rtsp_qualifications(code: str) -> str:
    for pattern, replacement in _RTSP_QUALIFICATIONS:
        code = re.sub(pattern, replacement, code)
    # A def_readwrite on the non-copyable UdpSocket Track members won't compile; make them read-only.
    for member in ("rtp_socket", "rtcp_socket"):
        code = code.replace(
            f'.def_readwrite("{member}", &espp::RtspSession::Track::{member}',
            f'.def_readonly("{member}", &espp::RtspSession::Track::{member}',
        )
    return code


# Methods that can block on network I/O or on joining the task thread. Calling them with the GIL
# held deadlocks whenever the blocked-on thread needs the GIL to invoke a python callback: e.g.
# Task.stop() joins the task thread while that thread is waiting for the GIL to call the python
# callback, so neither can proceed. pybind11 re-acquires the GIL automatically whenever a wrapped
# python callback is invoked from C++, so releasing it around these calls is safe. We append
# py::call_guard<py::gil_scoped_release>() as the last argument of each matching .def(...); the
# class is identified by the def's argument text (member pointer or lambda self-parameter), so all
# overloads (member pointer, py::overload_cast, lambda) are covered.
_GIL_RELEASE_METHODS = {
    "espp::Task": ["start", "stop"],
    "espp::Timer": ["start", "stop", "cancel"],
    "espp::TrajectoryPlanner": ["start_task", "stop_task"],
    "espp::FtpServer": ["start", "stop"],
    "espp::TcpSocket": ["connect", "transmit", "receive", "accept"],
    "espp::UdpSocket": ["send", "receive", "start_receiving", "stop_receiving"],
    "espp::RtspClient": [
        "send_request", "connect", "disconnect", "describe",
        "setup", "play", "pause", "teardown",
    ],
    "espp::RtspServer": ["start", "stop", "send_frame"],
    "espp::RtspSession": ["send_rtp_packet", "send_rtcp_packet"],
    "espp::ThreadPool": ["start", "stop", "submit"],
    # wait for a callback running on the topic's thread (and join that thread)
    "espp::EventManager": ["remove_subscriber", "clear"],
}

_GIL_GUARD = "py::call_guard<py::gil_scoped_release>()"


# Classes whose destructor joins a thread (a Task's thread, a Timer's, a TrajectoryPlanner's planning /
# callback tasks, ...). Deleting one from python runs that join with the GIL held, which deadlocks
# whenever the thread is waiting for the GIL to invoke its python callback, and at interpreter
# shutdown the thread can no longer get the GIL at all. These classes get the
# espp::py_detail::StopOnExitHolder holder (lib/python_bindings/stop_on_exit_holder.h): it deletes
# with the GIL released and registers the live object so the module's atexit hook stops its threads
# before finalisation. Only classes without a python-visible base can use it (pybind11 requires a
# derived class to share its base's holder kind); each needs a stop_for_exit() overload in the header.
_STOP_ON_EXIT_CLASSES = [
    "Task",
    "Timer",
    "TrajectoryPlanner",
    "ThreadPool",
    "FtpServer",
    "RtspServer",
]
_STOP_ON_EXIT_INCLUDE = '#include "stop_on_exit_holder.h"'


def _use_stop_on_exit_holders(code: str) -> str:
    for name in _STOP_ON_EXIT_CLASSES:
        bare = f"py::class_<espp::{name}>"
        replacement = f"py::class_<espp::{name}, espp::py_detail::StopOnExitHolder<espp::{name}>>"
        if bare in code:
            code = code.replace(bare, replacement)
        elif replacement not in code:
            print(f"WARNING: stop-on-exit holder for {name} did not match {bare}")
    if _STOP_ON_EXIT_INCLUDE not in code:
        anchor = '#include "espp.hpp"\n'
        assert anchor in code, "generated file does not include espp.hpp"
        code = code.replace(anchor, anchor + "\n" + _STOP_ON_EXIT_INCLUDE + "\n", 1)
    return code


def _find_call_end(code: str, open_paren: int) -> int:
    """Return the index of the ')' closing the call whose '(' is at open_paren.

    Skips over string literals (including escaped quotes) so parentheses inside docstrings do not
    unbalance the scan.
    """
    depth = 0
    i = open_paren
    while i < len(code):
        c = code[i]
        if c == '"':
            i += 1
            while i < len(code) and code[i] != '"':
                if code[i] == "\\":
                    i += 1
                i += 1
        elif c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                return i
        i += 1
    raise ValueError("unbalanced parentheses while scanning a .def(...) call")


def _add_gil_release_guards(code: str) -> str:
    for cls, methods in _GIL_RELEASE_METHODS.items():
        for name in methods:
            pattern = re.compile(r"\.def\(\s*\"" + re.escape(name) + r"\",")
            n = 0
            pos = 0
            while True:
                m = pattern.search(code, pos)
                if m is None:
                    break
                open_paren = m.start() + len(".def")
                close = _find_call_end(code, open_paren)
                body = code[m.start():close]
                # `cls::` matches member pointers / overload_casts; `cls ` and `cls&` match a
                # lambda's `(espp::Timer &self, ...)` parameter.
                if f"{cls}::" in body or f"{cls} " in body or f"{cls}&" in body:
                    if _GIL_GUARD not in body:
                        code = code[:close] + f", {_GIL_GUARD}" + code[close:]
                        n += 1
                        pos = close + len(_GIL_GUARD) + 2
                    else:
                        n += 1  # already guarded (pass is idempotent)
                        pos = close
                else:
                    pos = m.end()
            if n == 0:
                print(f"WARNING: gil-release guard for {cls}::{name} matched 0 defs")
    return code


# litgen does not emit base classes; declare them so the python-side
# UdpSocket/TcpSocket inherit the base Socket methods (set_dscp,
# set_receive_timeout, native_handle, ...) and the battery presets Battery's
# (update, state, ...).
_BASE_CLASS_FIX = {
    "py::class_<espp::TcpSocket>(": "py::class_<espp::TcpSocket, espp::Socket>(",
    "py::class_<espp::UdpSocket>(": "py::class_<espp::UdpSocket, espp::Socket>(",
    "py::class_<espp::BatteryLipo>(": "py::class_<espp::BatteryLipo, espp::Battery>(",
    "py::class_<espp::BatteryLion>(": "py::class_<espp::BatteryLion, espp::Battery>(",
}


def _fix_base_classes(code: str) -> str:
    # Like _fix_implicit_default_ctors: each pattern must apply exactly once. A
    # count of 0 means litgen's output drifted and python-side inheritance
    # would silently regress; > 1 means the pattern matched something it
    # should not have. Warn loudly either way so regeneration surfaces it.
    for old, new in _BASE_CLASS_FIX.items():
        # litgen may break the line between the template arguments and the `(`
        pattern = re.escape(old[:-1]) + r"(\s*)\("
        code, n = re.subn(pattern, lambda m, head=new[:-1]: head + m.group(1) + "(", code)
        if n != 1:
            print(f"WARNING: base-class fix `{old}` applied {n} times (expected 1); "
                  "the python class may not inherit its base - update _BASE_CLASS_FIX")
    return code


# The srcML inner-struct bug (above) also swallows the declaration right after
# such a class's constructor: Battery loses update(reading), leaving a bare
# `&espp::Battery::update` for the remaining update(reading, now) that is
# ambiguous between the two overloads. Pid loses update(error) the same way,
# leaving update(error, dt). Bind both, by exact text (exactly once).
_LOST_OVERLOAD_FIX = {
    (
        '.def("update",\n'
        '          &espp::Pid::update,\n'
        '          py::arg("error"), py::arg("dt"),'
    ): (
        '.def("update",\n'
        '          py::overload_cast<float>(&espp::Pid::update),\n'
        '          py::arg("error"),\n'
        '          "Update the PID controller with the latest error measurement, timing '
        'the integral and derivative with the clock since the previous call.")\n'
        '      .def("update",\n'
        '          py::overload_cast<float, float>(&espp::Pid::update),\n'
        '          py::arg("error"), py::arg("dt"),'
    ),
    (
        '.def("update",\n'
        '          &espp::Battery::update,\n'
        '          py::arg("reading"), py::arg("now"),'
    ): (
        '.def("update",\n'
        '          py::overload_cast<const espp::Battery::Reading &>(&espp::Battery::update),\n'
        '          py::arg("reading"),\n'
        '          "/ @brief Update the estimate with a reading taken now\\n/ @param reading The '
        'pack\'s voltage, current and charger state\\n/ @return The estimate")\n'
        '      .def("update",\n'
        '          py::overload_cast<const espp::Battery::Reading &, '
        'std::chrono::steady_clock::time_point>(&espp::Battery::update),\n'
        '          py::arg("reading"), py::arg("now"),'
    ),
}


def _fix_lost_overloads(code: str) -> str:
    for old, new in _LOST_OVERLOAD_FIX.items():
        n = code.count(old)
        if n != 1:
            print(f"WARNING: lost-overload fix {old.splitlines()[1].strip()!r} applied {n} times "
                  "(expected 1) - update _LOST_OVERLOAD_FIX")
        code = code.replace(old, new)
    return code


def _postprocess_generated(code: str) -> str:
    code = _fix_implicit_default_ctors(code)
    code = _fix_base_classes(code)
    code = _fix_lost_overloads(code)
    code = _fix_template_class_nested(code)
    code = _remove_static_instance_dups(code)
    code = _fix_class_holders(code)
    code = _fix_rtsp_qualifications(code)
    code = _fix_qualifications(code)
    code = _add_gil_release_guards(code)
    code = _use_stop_on_exit_holders(code)
    return code


def my_litgen_options() -> "litgen.LitgenOptions":
    import litgen

    # configure your options here
    options = litgen.LitgenOptions()

    # ///////////////////////////////////////////////////////////////////
    #  Root namespace
    # ///////////////////////////////////////////////////////////////////
    # The namespace espp is the C++ root namespace for the generated bindings
    # (i.e. no submodule will be generated for it in the python bindings)
    options.namespaces_root = ["espp"]
    # we don't actualy want to exclude the detail namespace
    options.namespace_exclude__regex = r"[Ii]nternal" # default was r"[Ii]nternal|[Dd]etail"

    # //////////////////////////////////////////////////////////////////
    # Basic functions bindings
    # ////////////////////////////////////////////////////////////////////
    # No specific option is needed for these basic bindings
    # litgen will add the docstrings automatically in the python bindings

    # //////////////////////////////////////////////////////////////////
    # Classes and structs bindings
    # //////////////////////////////////////////////////////////////////
    # No specific option is needed for these bindings.
    # - Litgen will automatically add a default constructor with named parameters
    #   for structs that have no constructor defined in C++.
    #  - A class will publish only its public methods and members
    # To prevent the generation of the default constructor with named parameters
    # for a specific struct, you can use the following option:
    options.struct_create_default_named_ctor__regex = r".*" # default
    options.class_create_default_named_ctor__regex = r".*"

    # ///////////////////////////////////////////////////////////////////
    #  Exclude functions and/or parameters from the bindings
    # ///////////////////////////////////////////////////////////////////
    # We want to exclude `inline void priv_SetOptions(bool v) {}` from the bindings
    # priv_ is a prefix for private functions that we don't want to expose
    # options.fn_exclude_by_name__regex = "run_on_core" # NOTE: this doesn't work since it seems to be parsing that fails for Task::run_on_core
    # Exclude Vector2d's floating-point-only members. They are guarded by a `requires` clause that
    # we strip at parse time (see _code_preprocess) so the class can be parsed; without the clause
    # litgen would otherwise bind them for Vector2d<int> too, which does not compile. These names are
    # unique to Vector2d, so excluding them globally is safe.
    # Socket::Info's from_sockaddr / ipv4_ptr / ipv6_ptr take or return raw sockaddr structs, and
    # color_code returns an fmt::text_style: none has a python type, so calling them could only
    # raise TypeError.
    options.fn_exclude_by_name__regex = (
        r"^(inv_magnitude|signed_angle|rotated|from_sockaddr|ipv4_ptr|ipv6_ptr|color_code)$")
    # Socket::set_option(level, name, const void *value, size): a raw-pointer option setter that
    # python cannot call usefully (the typed setters next to it cover the common options).
    # Vector2d::operator==: litgen already binds __eq__ (with the other comparisons) from
    # operator<=>, so binding operator== too would add an unreachable second __eq__ overload.
    # Vector2d::angle and Vector2d::projected_onto are floating-point only, like the names above
    # (Vector3d's are bound: it is bound for float and double only).
    options.fn_exclude_by_name_and_signature = {
        "set_option": "int, int, const void *, size_t",
        "operator==": "const Vector2d &",
        "angle": "const Vector2d &",
        "projected_onto": "const Vector2d &",
    }

    # we'd like the following classes to be able to pick up new attributes
    # dynamically (within python):
    # -
    options.class_dynamic_attributes__regex = r".*" # expose all classes to support dynamic attributes

    # Inside `inline void SetOptions(bool v, bool priv_param = false) {}`,
    # we don't want to expose the private parameter priv_param
    # (it is possible since it has a default value)
    # options.fn_params_exclude_names__regex = "^priv_"

    # ////////////////////////////////////////////////////////////////////
    # Override virtual methods in python
    # ////////////////////////////////////////////////////////////////////
    # The virtual methods of this class can be overriden in python
    options.class_template_options.add_specialization(r"WeightedConfig", ["espp::Vector2f"]) # NOTE: this doesn't seem to work
    options.class_template_options.add_specialization(r"Bezier", ["espp::Vector2f"])
    options.class_template_options.add_specialization(r"Bezier::Config", ["espp::Vector2f"]) # NOTE: this doesn't seem to work
    options.class_template_options.add_specialization(r"RangeMapper", ["int", "float"])
    options.class_template_options.add_specialization(r"RangeMapper::Config", ["int", "float"]) # NOTE: this doesn't seem to work
    options.class_template_options.add_specialization(r"Vector2d", ["int", "float"]) # NOTE: this still generates some bindings which are not specialized for some reason
    options.class_template_options.add_specialization(r"Vector3d", ["float", "double"])
    options.class_template_options.add_specialization(r"Quaternion", ["float", "double"])
    options.class_template_options.add_specialization(r"EulerAngles", ["float", "double"])
    options.class_template_options.add_specialization(r"AxisAngle", ["float", "double"])
    options.class_template_options.add_specialization(r"SwingTwist", ["float", "double"])

    # ////////////////////////////////////////////////////////////////////
    # Publish bindings for template functions
    # ////////////////////////////////////////////////////////////////////
    options.fn_template_options.add_specialization(r"^sgn$", ["int", "float"], add_suffix_to_function_name=False)

    # ////////////////////////////////////////////////////////////////////
    # Return values policy
    # ////////////////////////////////////////////////////////////////////
    # `FileSystem& get()` and `EventManager& get()` return references, that
    # python should not free, so we force the reference policy to be 'reference'
    # instead of 'automatic'
    options.fn_return_force_policy_reference_for_references__regex = "^get$"

    # ////////////////////////////////////////////////////////////////////
    #  Boxed types
    # ////////////////////////////////////////////////////////////////////
    # Adaptation for `inline void SwitchBoolValue(bool &v) { v = !v; }`
    # SwitchBoolValue is a C++ function that takes a bool parameter by reference and changes its value
    # Since bool are immutable in python, we can to use a BoxedBool instead
    options.fn_params_replace_modifiable_immutable_by_boxed__regex = "^SwitchBoolValue$"

    # ////////////////////////////////////////////////////////////////////
    #  Published vectorized math functions and namespaces
    # ////////////////////////////////////////////////////////////////////
    # The functions in the MathFunctions namespace will be also published as vectorized functions
    # options.fn_namespace_vectorize__regex = r"^espp::MathFunctions$"  # Do it in this namespace only
    options.fn_vectorize__regex = r".*"  # For all functions

    # ////////////////////////////////////////////////////////////////////
    # Format the python stubs with black
    # ////////////////////////////////////////////////////////////////////
    # Set to True if you want the stub file to be formatted with black
    options.python_run_black_formatter = False

    # ////////////////////////////////////////////////////////////////////
    # Parse-time preprocessing (strip trailing C++20 requires-clauses)
    # ////////////////////////////////////////////////////////////////////
    # Without this, srcmlcpp mis-parses Vector2d (its members use trailing requires-clauses) and the
    # `Vector2d` template specializations above silently fail to generate. See _code_preprocess.
    options.srcmlcpp_options.code_preprocess_function = _code_preprocess

    return options


def _format_with_repo_clang_format(repository_dir: str, path: str) -> None:
    """Format the generated C++ the way the commit hook will, so the file is committed as generated.

    Runs the repository's pre-commit clang-format hook (pinned in .pre-commit-config.yaml), not
    whatever clang-format is on PATH: versions format differently.
    """
    import shutil
    import subprocess

    pre_commit = shutil.which("pre-commit")
    if pre_commit is None:
        raise SystemExit(
            "pre-commit not found: install it (pip install pre-commit) so the generated bindings "
            "are formatted with the repository's pinned clang-format")
    rel = os.path.relpath(path, repository_dir)
    # clang-format is not always idempotent on the long generated chains: one pass can leave a
    # block that a second pass (the commit hook's) reformats. Run it until it changes nothing, so
    # the file is a fixed point of the hook. Exit code 1 means "files were modified", 0 unchanged.
    for _ in range(5):
        result = subprocess.run([pre_commit, "run", "clang-format", "--files", rel],
                                cwd=repository_dir, capture_output=True, text=True)
        if result.returncode == 0:
            break
        if result.returncode != 1:
            raise SystemExit(f"clang-format failed:\n{result.stdout}{result.stderr}")
    else:
        raise SystemExit(f"clang-format did not settle on {rel} after 5 passes")
    print(f"Formatted {path} with the pre-commit clang-format hook")


def autogenerate() -> None:
    import litgen

    repository_dir = os.path.realpath(os.path.dirname(__file__) + "/../")
    output_dir = repository_dir + "/lib/python_bindings"

    include_dir = repository_dir + "/components/"
    # Order matters beyond compiling: pybind11 writes each function's signature
    # when it is bound, so a type used in a signature must be bound before it,
    # or the signature (help(), and the generated .pyi) shows its C++ name.
    header_files = [include_dir + "logger/include/logger.hpp", # before everything: Logger::Verbosity
                    include_dir + "base_component/include/base_component.hpp",
                    # cdr.hpp is excluded: template-based API, python uses pycdr2 instead (see note above).
                    include_dir + "cobs/include/cobs.hpp",
                    include_dir + "cobs/include/cobs_stream.hpp",
                    include_dir + "color/include/color.hpp",
                    # include_dir + "file_system/include/file_system.hpp", # can't deal with singleton that does not support constructor / destructor
                    include_dir + "ftp/include/ftp_server.hpp",
                    # include_dir + "ftp/include/ftp_client_session.hpp", can't deal with tcpsocket unique ptr in constructor
                    # battery after logger: its Configs' log_level defaults need
                    # Logger::Verbosity registered first
                    include_dir + "battery/include/battery.hpp",
                    include_dir + "battery/include/battery_lipo.hpp",
                    include_dir + "battery/include/battery_lion.hpp",
                    include_dir + "math/include/vector2d.hpp", # have to set class template options; before bezier
                    include_dir + "math/include/vector3d.hpp", # have to set class template options
                    include_dir + "math/include/quaternion.hpp", # have to set class template options; after vector3d
                    include_dir + "math/include/bezier.hpp", # have to set class template options
                    include_dir + "math/include/fast_math.hpp",
                    include_dir + "math/include/gaussian.hpp",
                    include_dir + "math/include/range_mapper.hpp", # have to set class template options
                    include_dir + "ndef/include/ndef.hpp",
                    include_dir + "pid/include/pid.hpp",
                    # NOTE: must come before socket / thread_pool: their bindings use QosBand
                    # values as default arguments (defaults are converted at def time).
                    include_dir + "thread_pool/include/qos_band.hpp",

                    include_dir + "task/include/task.hpp", # before socket: UdpSocket takes a Task::BaseConfig

                    include_dir + "socket/include/dscp.hpp",
                    include_dir + "socket/include/socket.hpp",
                    include_dir + "socket/include/tcp_socket.hpp",
                    include_dir + "socket/include/udp_socket.hpp",
                    include_dir + "timer/include/timer.hpp",
                    include_dir + "event_manager/include/event_manager.hpp", # after task: add_subscriber takes a Task::BaseConfig

                    # NOTE: depends on timer and base_component
                    include_dir + "trajectory_planner/include/trajectory_planner.hpp",

                    # NOTE: this must come after task and base_component since it depends on them
                    include_dir + "thread_pool/include/thread_pool.hpp",

                    # NOTE: socket/include/socket_reactor.hpp is intentionally NOT generated here.
                    # srcmlcpp cannot parse SocketReactor (its Config/Entry brace-init defaults with
                    # parenthesized/cast expressions trip srcmlcpp's brace-init fixer), and its TCP
                    # callbacks take std::unique_ptr<TcpSocket> / TcpSocket& which litgen cannot bind
                    # (the same reason ftp_client_session is excluded). It is instead bound by hand in
                    # python_bindings/socket_reactor_bindings.cpp (registered via py_init_socket_reactor
                    # in module.cpp), and is fully available in the C++ host library.

                    # NOTE: this must come after vector2d.hpp and range_mapper.hpp since it depends on them!
                    include_dir + "joystick/include/joystick.hpp",

                    # NOTE: RtpsParticipant has many nested types (GuidPrefix, EntityId,
                    # Locator::Kind, ...), std::function callbacks, and std::span APIs that litgen
                    # does not bind cleanly (it emits unqualified nested type names that do not
                    # compile). Like cdr, it is best exposed via a hand-written shim; deferred for
                    # now so the rest of the module generates and compiles.
                    # include_dir + "rtps/include/rtps.hpp",

                    # NOTE: this must come after socket since it depends on it!
                    include_dir + "rtsp/include/rtp_types.hpp",
                    include_dir + "rtsp/include/rtp_packet.hpp", # before the (de)packetizers that take it
                    include_dir + "rtsp/include/rtp_jpeg_packet.hpp", # before jpeg_frame
                    include_dir + "rtsp/include/jpeg_header.hpp", # before jpeg_frame
                    include_dir + "rtsp/include/jpeg_frame.hpp", # before the mjpeg depacketizer's frame callback
                    include_dir + "rtsp/include/rtp_depacketizer.hpp",
                    include_dir + "rtsp/include/rtp_packetizer.hpp",
                    include_dir + "rtsp/include/generic_depacketizer.hpp",
                    include_dir + "rtsp/include/generic_packetizer.hpp",
                    include_dir + "rtsp/include/h264_depacketizer.hpp",
                    include_dir + "rtsp/include/h264_packetizer.hpp",
                    include_dir + "rtsp/include/mjpeg_depacketizer.hpp",
                    include_dir + "rtsp/include/mjpeg_packetizer.hpp",
                    include_dir + "rtsp/include/rtcp_packet.hpp",
                    include_dir + "rtsp/include/rtsp_client.hpp",
                    include_dir + "rtsp/include/rtsp_server.hpp",
                    include_dir + "rtsp/include/rtsp_session.hpp",

                    # filters:
                    include_dir + "filters/include/lowpass_filter.hpp",
                    include_dir + "filters/include/simple_lowpass_filter.hpp",

                    # these are template classes so I've not ipmlemented them into python bindings yet
                    # include_dir + "filters/include/transfer_function.hpp",
                    # include_dir + "filters/include/sos_filter.hpp",
                    # include_dir + "filters/include/biquad_filter.hpp",
                    # include_dir + "filters/include/butterworth_filter.hpp",

                    # state machine:
                    # include_dir + "state_machine/include/deep_history_state.hpp",
                    # include_dir + "state_machine/include/shallow_history_state.hpp",
                    # include_dir + "state_machine/include/state_base.hpp",
                    # include_dir + "state_machine/include/magic_enum.hpp",

                    # csv (template header):
                    # include_dir + "csv/include/csv.hpp",

                    # tabulate (template header):
                    # include_dir + "tabulate/include/tabulate.hpp",

                    # serialization (template header):
                    # include_dir + "serialization/include/serialization.hpp",

                    # persistent_data (class template over the app's own version types):
                    # include_dir + "persistent_data/include/persistent_data.hpp",
    ]

    from codemanip import code_utils

    pydef_file = output_dir + "/pybind_espp.cpp"
    # Only the pydef / glue code is written. The shipped .pyi stubs are generated
    # from the BUILT module by generate_stubs.py (pybind11-stubgen), which sees
    # the real signatures, inheritance and the hand-written modules too.
    generator = litgen.LitgenGenerator(my_litgen_options())
    for header in header_files:
        generator.process_cpp_file(header)
    code_utils.write_generated_code_between_markers(pydef_file, "litgen_pydef", generator.pydef_code())
    code_utils.write_generated_code_between_markers(pydef_file, "litgen_glue_code", generator.glue_code())

    # Reapply the fixes that litgen/srcmlcpp cannot do via options, so the generated file compiles
    # without any manual editing (see _postprocess_generated).
    with open(pydef_file, "r") as f:
        code = f.read()
    code = _postprocess_generated(code)
    with open(pydef_file, "w") as f:
        f.write(code)
    print(f"Post-processed {pydef_file}")

    _format_with_repo_clang_format(repository_dir, pydef_file)
    # NOTE: all fixups are applied statically in _postprocess_generated() above, so the generated
    # file compiles with no manual edits and without a build step. fix_generated_bindings.py is kept
    # as an optional diagnostic: if a future litgen version introduces *new* unqualified names, run
    # it to have clang's "did you mean ..." suggestions point them out (and to extend the static maps).


if __name__ == "__main__":
    autogenerate()
